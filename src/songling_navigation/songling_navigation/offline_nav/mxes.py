"""MX_CAN-SV3.03-1 classic SocketCAN frames and differential-drive geometry."""

from dataclasses import dataclass
import math
from pathlib import Path
import socket
import struct
import time

COMMAND_ID = 0x1801E600
FEEDBACK_ID = 0x1801E001
CAN_FRAME = struct.Struct("=IB3x8s")
# Linux SO_TIMESTAMPNS_OLD on the 64-bit Jetson (not exposed by Python 3.10).
TIMESTAMP_NS = getattr(socket, "SO_TIMESTAMPNS", 35)
TIMESPEC = struct.Struct("@ll")
FEEDBACK_TIMEOUT = 0.5
# MX_CAN-SV3.03-1, fault table (decimal). Gaps are reserved.
FAULTS = {
    0: "正常", 1: "驱动器故障", 5: "过流", 6: "过压", 7: "欠压", 8: "过温",
    27: "UART 通讯故障", 28: "RS485 通讯故障", 29: "CAN 通讯故障",
    30: "摇杆故障", 31: "转把故障",
}
for index, fault in enumerate(("超速", "过载", "缺相", "抱闸", "编码器", "过温", "霍尔故障", "堵转")):
    FAULTS[11 + 2 * index] = f"M2 {fault}"
    FAULTS[12 + 2 * index] = f"M1 {fault}"


def extended_id(identifier):
    if type(identifier) is not int or not 0 <= identifier <= socket.CAN_EFF_MASK:
        raise ValueError("无效的 CAN 扩展帧 ID")
    return socket.CAN_EFF_FLAG | identifier


def decode_feedback(frame, feedback_id=FEEDBACK_ID):
    if len(frame) != CAN_FRAME.size:
        return None
    identifier, length, payload = CAN_FRAME.unpack(frame)
    # Exact equality also rejects RTR, error and standard frames.
    if identifier != extended_id(feedback_id) or length != 8:
        return None
    fault, temperature, m2, m1, voltage = struct.unpack(">BBhhH", payload)
    return dict(error_code=fault, fault_message=FAULTS.get(fault, "未知故障"),
                temperature_c=temperature, m1_rpm=m1, m2_rpm=m2,
                battery_voltage=voltage / 10.0)


@dataclass(frozen=True)
class DriveGeometry:
    track_m: float
    wheel_diameter_m: float
    motor_turns_per_wheel_turn: float
    left_motor: int
    m1_forward_sign: int
    m2_forward_sign: int

    def __post_init__(self):
        for value in (self.track_m, self.wheel_diameter_m, self.motor_turns_per_wheel_turn):
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise ValueError("轮距、轮径和传动比必须为正数")
        if type(self.left_motor) is not int or self.left_motor not in (1, 2):
            raise ValueError("请确认左轮为 M1 或 M2")
        for sign in (self.m1_forward_sign, self.m2_forward_sign):
            if type(sign) is not int or sign not in (-1, 1):
                raise ValueError("请确认两路电机的前进方向为 1 或 -1")

    @property
    def metres_per_second_per_rpm(self):
        return math.pi * self.wheel_diameter_m / (60 * self.motor_turns_per_wheel_turn)

    def body_velocity(self, m1_rpm, m2_rpm):
        scale = self.metres_per_second_per_rpm
        left = m1_rpm * self.m1_forward_sign * scale
        right = m2_rpm * self.m2_forward_sign * scale
        if self.left_motor == 2:
            left, right = right, left
        return (left + right) / 2, (right - left) / self.track_m

    def speed_frame(self, linear, angular, *, max_rpm, ramp, command_id=COMMAND_ID):
        """Encode a speed command for offline verification, without bus access."""
        if not math.isfinite(linear) or not math.isfinite(angular):
            raise ValueError("速度必须为有限数值")
        if type(max_rpm) is not int or not 1 <= max_rpm <= 30000:
            raise ValueError("请指定电机转速上限")
        if type(ramp) is not int or not 1 <= ramp <= 255:
            raise ValueError("请指定加减速度，单位为 10 rpm/s")
        delta = angular * self.track_m / 2
        m1 = round((linear - delta) / self.metres_per_second_per_rpm)
        m2 = round((linear + delta) / self.metres_per_second_per_rpm)
        if self.left_motor == 2:
            m1, m2 = m2, m1
        if max(abs(m1), abs(m2)) > max_rpm:
            raise ValueError("差速指令超过电机转速上限")
        payload = struct.pack(">BhBhBB", 0xC3, m2 * self.m2_forward_sign, ramp,
                              m1 * self.m1_forward_sign, ramp, 0)
        return CAN_FRAME.pack(extended_id(command_id), 8, payload)


class FeedbackReader:
    """Receive only. Reconnect on interface loss and preserve kernel RX times."""

    def __init__(self, interface, feedback_id=FEEDBACK_ID):
        if not interface or Path(interface).name != interface or interface in (".", ".."):
            raise ValueError("请指定 CAN 接口名")
        self.interface = interface
        self.feedback_id = feedback_id
        # Including CAN_ERR_FLAG in this mask registers an error-frame filter.
        data_frame_mask = socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG | socket.CAN_EFF_MASK
        self.filter = struct.pack("=II", extended_id(feedback_id), data_frame_mask)
        self.channel = None
        self.retry_at = 0
        self.message = "等待 CAN 接口"

    def close(self):
        if self.channel is not None:
            self.channel.close()
            self.channel = None

    def connect(self):
        flags = Path("/sys/class/net") / self.interface / "flags"
        if not flags.exists():
            self.message = "未检测到接口"
            return
        if not int(flags.read_text(), 16) & 1:
            self.message = "接口未启用"
            return
        self.channel = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.channel.setblocking(False)
        self.channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, self.filter)
        self.channel.setsockopt(socket.SOL_SOCKET, TIMESTAMP_NS, 1)
        self.channel.bind((self.interface,))
        self.message = f"等待扩展帧 {self.feedback_id:08X}"

    def read(self):
        if self.channel is None and time.monotonic() < self.retry_at:
            return
        try:
            if self.channel is None:
                self.retry_at = time.monotonic() + 1
                self.connect()
                if self.channel is None:
                    return
            for _ in range(32):
                frame, ancillary, flags, _ = self.channel.recvmsg(
                    CAN_FRAME.size, socket.CMSG_SPACE(TIMESPEC.size))
                if flags & (socket.MSG_DONTROUTE | socket.MSG_TRUNC | socket.MSG_CTRUNC):
                    continue
                sample = decode_feedback(frame, self.feedback_id)
                if sample is None:
                    continue
                for level, kind, data in ancillary:
                    if level == socket.SOL_SOCKET and kind == TIMESTAMP_NS:
                        sec, nsec = TIMESPEC.unpack(data)
                        stamp_ns = sec * 1_000_000_000 + nsec
                        if 0 <= time.time_ns() - stamp_ns <= FEEDBACK_TIMEOUT * 1e9:
                            yield stamp_ns, sample
        except BlockingIOError:
            return
        except OSError as exc:
            self.close()
            self.message = f"CAN 接收失败：{exc.strerror}"
            self.retry_at = time.monotonic() + 1
