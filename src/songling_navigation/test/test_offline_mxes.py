"""MX_CAN-SV3.03-1 examples and synthetic RX data, no physical bus required."""

import socket
import struct
import threading
import time
from types import SimpleNamespace

import pytest

from songling_navigation.offline_nav import mxes


def feedback():
    return mxes.CAN_FRAME.pack(0x9801E001, 8, bytes.fromhex("0B 25 FF 9C 00 32 01 E7"))


def test_feedback_order_sign_and_units():
    assert mxes.decode_feedback(feedback()) == dict(
        error_code=11, fault_message="M2 超速", temperature_c=37,
        m2_rpm=-100, m1_rpm=50, battery_voltage=48.7)
    assert mxes.decode_feedback(feedback()[1:]) is None
    for identifier, length in [(0x1801E001, 8), (0x9801E600, 8), (0x9801E001, 7),
                               (0xD801E001, 8), (0xB801E001, 8)]:
        assert mxes.decode_feedback(mxes.CAN_FRAME.pack(identifier, length, bytes(8))) is None


def test_section_2_4_speed_example_and_limits():
    drive = mxes.DriveGeometry(1., .4, 10., 1, 1, 1)
    v = drive.metres_per_second_per_rpm * 50
    assert drive.speed_frame(v, 0, max_rpm=50, ramp=100) == mxes.CAN_FRAME.pack(
        0x9801E600, 8, bytes.fromhex("C3 00 32 64 00 32 64 00"))
    for speed in [float("nan"), float("inf"), 2 * v]:
        with pytest.raises(ValueError):
            drive.speed_frame(speed, 0., max_rpm=50, ramp=100)
    with pytest.raises(ValueError):
        mxes.DriveGeometry(0, .4, 10, 1, 1, 1)


def test_m2_left_with_inverted_m1_and_left_turn():
    drive = mxes.DriveGeometry(1., .4, 10., 2, -1, 1)
    v, w = drive.body_velocity(-100, 50)
    scale = drive.metres_per_second_per_rpm
    assert (v, w) == pytest.approx((75 * scale, 50 * scale))
    assert drive.speed_frame(v, w, max_rpm=100, ramp=10)[8:] == bytes.fromhex(
        "C3 00 32 0A FF 9C 0A 00")


def test_reader_skips_old_untimed_and_echoed_frames():
    reader = mxes.FeedbackReader("can1")
    # SocketCAN reserves CAN_ERR_FLAG in the mask for error subscriptions.
    assert struct.unpack("=II", reader.filter) == (0x9801E001, 0xDFFFFFFF)
    now = time.time_ns()

    def ancillary(ns):
        return [(socket.SOL_SOCKET, mxes.TIMESTAMP_NS, mxes.TIMESPEC.pack(*divmod(ns, 10**9)))]

    queue = [(feedback(), ancillary(now - 10**9), 0, None),
             (feedback(), [], 0, None),
             (feedback(), ancillary(now), socket.MSG_DONTROUTE, None),
             (feedback(), ancillary(now), 0, None)]

    def recvmsg(*args):
        if not queue:
            raise BlockingIOError()
        return queue.pop(0)

    reader.channel = SimpleNamespace(recvmsg=recvmsg)
    assert list(reader.read()) == [(now, mxes.decode_feedback(feedback()))]


def test_odometry_requires_calibration_and_fresh_fault_free_frames():
    pytest.importorskip("rclpy")
    from songling_navigation.offline_nav.ros_bridge import NavigationBridge

    published = []
    bridge = SimpleNamespace(
        state_lock=threading.RLock(), drive=None, wheel_stamp_ns=0, last_mxes_stamp_ns=0,
        wheel_x=0., wheel_y=0., wheel_yaw=0., demo=False,
        odom_pub=SimpleNamespace(publish=published.append),
        mxes=SimpleNamespace(interface="can1", message="等待反馈"))
    now = time.time_ns()

    def receive(ms, code=0):
        sample = dict(m1_rpm=60, m2_rpm=60, error_code=code, fault_message=mxes.FAULTS[code])
        bridge.mxes.read = lambda: [(now + ms * 10**6, sample)]
        NavigationBridge.receive_mxes(bridge)

    receive(-400)
    assert not published and "标定" in NavigationBridge.chassis_block_reason(bridge)
    bridge.drive = mxes.DriveGeometry(1., .4, 10., 1, 1, 1)
    receive(-300)
    receive(-200)
    assert len(published) == 2
    assert published[-1].pose.pose.position.x == pytest.approx(.1 * .04 * 3.141592653589793)
    receive(-100, 29)
    receive(-200)
    assert len(published) == 2 and "CAN 通讯故障" in NavigationBridge.chassis_block_reason(bridge)
    receive(0)
    assert len(published) == 3
    assert published[-1].pose.pose.position.x == published[-2].pose.pose.position.x
    assert "只读" in NavigationBridge.chassis_block_reason(bridge)
    bridge.chassis_seen -= 1.
    assert "等待反馈" in NavigationBridge.chassis_block_reason(bridge)
