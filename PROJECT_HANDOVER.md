# 松灵无人车项目交接与大车适配

更新于 2026-12-17。大车采用差分变速底盘，车长 1.90 米、车宽 1.20 米。项目已试配差速底盘，实车 CAN 反馈和样例地图规划已验证。指令下发、差速行驶、里程计和停车尚未在大车上验收。

## 快速启动

在 `~/songling/songling_ws` 下任选一个入口。退出用 Ctrl+C，网页地址为 `http://127.0.0.1:8080/simple`。

| 入口 | 用途 |
| --- | --- |
| 双击 `start_navigation.sh` 或执行 `./start_navigation.sh` | 默认等同于 `./start_navigation.sh --mxes can0 500000`，使用原园区地图，查看真实 CAN、G90 状态。缺少 can0 也能打开网页。 |
| `./start_navigation.sh --preview` | 无需接线。使用样例地图、仿真定位和大车尺寸，单独存放在 `~/.local/share/songling/offline_maps/mxes_demo`，ROS 域为 93。点击“应用地图”，选择终点，点击“规划路径”。 |
| `./start_navigation.sh --mxes can0 500000` | 显式指定 CAN 接口和速率。换转接器后按实际接口名调整。末项也可指定 `1000000`。已启用接口沿用现有速率。 |
| `./start_navigation.sh --hunter` | 仅供原 Hunter 小车，使用 can0 并开启运动。大车禁用此入口。 |

## 1. 当前文件和代码结构

| 位置 | 用途 |
| --- | --- |
| [start_navigation.sh](start_navigation.sh) | 选择底盘和 CAN 接口，加载 ROS 2 Humble、启动导航与网页。 |
| [mxes.py](src/songling_navigation/songling_navigation/offline_nav/mxes.py) 和 [mxes.yaml](src/songling_navigation/config/mxes.yaml) | 美信 CAN 接收、反馈解码、故障表、差速换算与离线指令编码。配置反馈 ID 与轮组标定参数。 |
| [songling_navigation/launch](src/songling_navigation/launch) | 系统入口。`gps_navigation.launch.py` 装配底盘、RTK、TF、EKF 和 Nav2。`offline_navigation.launch.py` 启动网页、离线 Nav2 和可选的仿真底盘。 |
| [songling_navigation/config](src/songling_navigation/config) | `offline_nav2.yaml` 配置主用的离线规划、控制与代价地图。`ekf_odom*.yaml`、`ekf_map*.yaml` 配置定位，含无雷达版本。`navsat_transform.yaml` 配置 RTK 投影和固定 datum，`pc_to_scan.yaml` 配置点云切片。 |
| [offline_nav/](src/songling_navigation/songling_navigation/offline_nav) | `server.py` 提供网页和 API。`maps.py` 生成可行驶栅格、禁行掩码和车身碰撞检测用地图。`store.py` 保存和导出地图。`registration.py`、`geodetic.py` 处理地图配准与坐标投影。 |
| [ros_bridge.py](src/songling_navigation/songling_navigation/offline_nav/ros_bridge.py) | 网页与 ROS 的控制入口。应用地图，发起 Nav2 规划、导航和取消，检查底盘、里程计、定位、路径、指令和激光反馈，Hunter 模式下发布底盘速度。美信模式只接收反馈，轮组标定后发布里程计。 |
| [离线导航模块](src/songling_navigation/songling_navigation/offline_nav) | `heading_search.py` 搜索航点进出朝向。`planner_sync.py` 同步地图分辨率相关的 Hybrid 规划参数。`mission.py` 保存任务断点。`collision.py` 保存碰撞触发前的数据。`demo.py` 提供仿真底盘。 |
| [web/offline_nav/](src/songling_navigation/web/offline_nav) | `/` 使用 `index.html`、`app.js`，`/simple` 使用 `simple.html`、`simple.js`。速度档位、地图编辑、任务选择和状态提示从这里查。 |
| [behavior_trees/](src/songling_navigation/behavior_trees) | `offline_fixed_*.xml` 用于无雷达模式，按启动任务时生成的固定路径执行。`offline_*.xml` 用于雷达模式，包含跟踪失败后的清图与重规划。 |
| [urdf/songling.urdf](src/songling_navigation/urdf/songling.urdf) | 定义 `base_link` 到 `navsat_link`、`unilidar_lidar`、`camera_link` 的安装外参。 |
| [hunter_ros2/](src/hunter_ros2) 和 [ugv_sdk/](src/ugv_sdk) | 小车底盘的 ROS 节点、状态消息及 AgileX 底层协议。主要读 `hunter_base.launch.py`、`hunter_base_ros.cpp` 和 `hunter_messenger.hpp`。 |
| [wheeltec_gps_driver/](src/wheeltec_gps_driver) 和 [nmea_navsat_driver/](src/nmea_navsat_driver) | 当前 RTK 启动配置和 NMEA 串口解析。`wheeltec_dual_rtk_driver/` 是仓库中的另一套 RTK 驱动。 |
| [unilidar_ros2/](src/unilidar_ros2) 和 [unitree_lidar_sdk/](src/unitree_lidar_sdk) | 宇树雷达 ROS 驱动和 SDK。`spark-fast-lio-main/`、`point_lio_ros2/` 是建图相关实现，`pcd2pgm/` 负责栅格转换。Astra 和 YOLO 包用于可选感知入口。 |
| [maps/](src/songling_navigation/maps) 和 [PCD/](src/songling_navigation/PCD) | `maps/xidian_hangzhou/` 是随仓库提供的园区参考底图。`PCD/` 有历史栅格、大体积点云和转换脚本。部分 `.pcd` 由 Git 忽略，需要从原设备另行备份。 |
| [test/](src/songling_navigation/test) | `test_offline_*.py` 覆盖地图、配准、速度保护、任务恢复等逻辑。`integration_offline_*` 和 `test/native/` 用于 ROS/Nav2 集成与原生回归。 |

从 `src/` 修改源码。`build/`、`install/`、`log/` 由 `colcon` 生成，换机器时在新路径重新构建。`songling_navigation` 的 `package.xml` 声明 `ament_python`，`setup.py` 注册 `offline_map_editor`、`offline_demo_robot` 并安装 launch、配置、行为树和网页资源。`reports/` 和 `outputs/` 保存项目汇报与技术资料。

## 2. 启动方式和数据链路

| 场景 | 使用入口与注意事项 |
| --- | --- |
| 园区离线地图导航 | `gps_navigation.launch.py use_offline_map:=True` 使用 `offline_nav2.yaml`，默认 `use_lidar:=False`、`offline_enable_motion:=False`。单独运行此 launch 默认仍会加载 Hunter。大车请用上方默认脚本，或明确指定 `use_hunter_base:=False mxes_interface:=can0`。 |
| 只编辑地图或检查规划 | `ros2 run songling_navigation offline_map_editor` 只启动网页；`offline_navigation.launch.py demo:=true sample_map:=true` 可用仿真底盘和样例图检查 ROS 联动。 |
| 普通 GPS 导航 | `gps_navigation.launch.py` 的非离线分支当前使用 `config/2026-08-06-1.yaml`。调整离线导航时查 `offline_nav2.yaml`。 |
| 相机与建图 | `gps_navigation_yolo.launch.py` 是带 Astra 和 YOLO 的入口，使用 `nav2_official_base_new.yaml`。`mapping_l2.launch.yaml` 启动 `spark_fast_lio`，读取宇树雷达的点云和 IMU。`map_navigation.launch.py` 中 Nav2/AMCL 仍处于注释状态。 |

```text
小车控制   网页 → offline_map_workbench → Nav2 → /offline_nav/cmd_vel
       → NavigationBridge 检查并限速 → /cmd_vel → 底盘驱动
小车反馈   底盘 → /odom、/hunter_status → NavigationBridge
大车反馈   SocketCAN → FeedbackReader → NavigationBridge → 网页，标定后发布 /odom
定位   /odom + /gps/fix + /gps/pose → RTK 航向适配、NavSatTransform、局部与全局 EKF
       → /odometry/local、/odometry/global，TF 为 map → odom → base_link
激光   /unilidar/cloud → 点云切片 → /scan → Nav2 代价地图与速度保护（启用雷达时）
```

`/map` 与禁行掩码按 `clearance_m` 给车心留出安全边距。`/offline_nav/footprint_map` 保留物理边界和障碍，由局部控制器结合车身轮廓判断碰撞。无雷达模式依赖已标注地图，无法检测新出现的行人或障碍。

在工作区根目录构建并核对包路径。依赖安装和设备权限说明见 [README.md](README.md)。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 pkg prefix songling_navigation
```

这台主机的实际工作区为 `~/songling/songling_ws`，`~/songling_ws` 是指向它的软链接。脚本从自身位置定位工作区。换机后若继续使用文件管理器关联，需更新 `~/.local/share/applications/songling-navigation-launch.desktop` 中的绝对路径。若使用历史地图，`PCD/final_map.yaml` 的 `image` 也需要从原机绝对路径改为可随地图搬迁的相对路径。

### 已验证的 CAN 接收链路

实车 USB-CAN 转接器为 `1d50:606f`，由 `gs_usb` 驱动，Jetson 接口为 `can0`。2026-12-16 按 500 kbit/s 收到美信 MXES-1KW-69V4.01 的 8 字节扩展反馈 `0x1801E001`，平均间隔约 101 ms。双击入口启动后，网页接口读到电压约 49.8 V、温度 26 ℃、M1 和 M2 均为 0 rpm，驱动器上报故障码 29（CAN 通讯故障）。本次测试发送了 0 帧，反馈记录对应这次接入的驱动器。

上位机已读回该驱动器的 CAN 模式、500 kbit/s、扩展帧、接收 ID `0x1801E600`、发送 ID `0x1801E001`、发送间隔 100 ms 和失联停机时间 1.5 s。1.5 s 是读回的参数值，实际失联停车还需验证。现场资料在 `48v100A双驱驱动器` 目录，主要使用 V4.01 通用说明书、V4.01 上位机和《MX_CAN-SV3.03-1通讯协议》。

脚本对已关闭的 CAN 接口尝试用 `sudo -n` 启用只听模式，退出时关闭由脚本启用的接口。已启用的接口沿用当前配置。网页底部显示 CAN 状态，原始数据可查 `/api/state` 的 `runtime.chassis`。

## 3. 地图和历史任务交接

- 默认运行数据目录是 `~/.local/share/songling/offline_maps/xidian_hangzhou_lvxuelu177`。换主机时从原机备份整个目录，或在原网页导出地图包。完整备份才能保留历史快照、任务断点与碰撞诊断。实车 launch 用 `offline_store` 指定其他数据目录。
- `latest.json` 指向当前快照。每份快照包含 `project.json`（可行驶区、禁行区、航点、边距）、`original.yaml/.pgm`、`navigation.yaml/.pgm`、`keepout.yaml/.pgm` 及可选的 `basemap.png`。复制时保留目录结构和相对路径。网页的“地图保存位置”显示服务端实际目录。
- `mission.json` 记录任务进度，重启后可由操作员选择继续。`diagnostics/collision-latest.json` 记录最近一次碰撞诊断，包括局部栅格、位姿变换和预测轨迹。更换车辆后先用新地图或新任务做验收，历史任务留作查阅。
- 本机核对时，`latest.json` 指向 `20261125-163154-b5052466`。该快照标记为已配准，保存了 1 个可行驶区、25 个禁行区和 0 个航点，`clearance_m` 为 `0.65 m`。仓库随附底图仍标记为未配准。大车需用现场参考点重新核对现有快照、固定 datum 和实际 `map → base_link` 的一致性。

## 4. 接手人需要做的工作

### 4.1 解决遥控和 CAN 控制的切换问题

当前无法用遥控器或导航界面直接切换控制模式。现场的做法是用 Windows 上的美信 V4.01 上位机和 USB 编程线**分别连接两台控制器，逐台修改并保存 `Type` 参数**。手动驾驶使用 `Remote`，Jetson 控制使用 `CAN`。切换前让车停稳，记录两台控制器各自的原始参数。切换后逐台重新读回，确认两台处于预期模式。恢复遥控时，按同样流程逐台改回原先记录的遥控参数。

后续如果需要在现场快速切换，向厂家确认该固件是否支持外部模式选择或遥控接管，核实两路控制权的优先级，并在实车验证切换和停止行为。现阶段按上位机逐台切换，CAN 模式试车前要先验证独立急停。

### 4.2 完成指令下发并验证差分变速底盘

差速换算和美信报文已经在代码中试配并通过离线测试。**当前大车入口只接收 CAN 反馈，指令发送端还未接入，未验证实车运动。** 现场需要完成以下工作。

| 工作 | 完成标准 |
| --- | --- |
| 标定驱动轮 | 实测轮距、有效轮径和减速比。记录 M1/M2 对应的车轮以及前进时各自的转速符号，填入 [mxes.yaml](src/songling_navigation/config/mxes.yaml) 的 `geometry`。轮距取两驱动轮中心之间的距离。 |
| 接入速度指令 | 使用 [mxes.py](src/songling_navigation/songling_navigation/offline_nav/mxes.py) 的差速换算和报文编码，将线速度和车体角速度换算为左右轮指令。落实转速与加减速度限制、硬件急停联锁、控制权检查及指令和反馈超时处理。联调查明驱动器故障码 29 的触发条件和恢复行为。 |
| 验证底盘运动和停车 | 固定车体并让驱动轮离地，确认急停可用后做零速和单轮低速点动。核对左右轮方向及反馈，验证急停、断指令和断反馈时的停车。再在隔离场地低速测直行、转向、停车距离和 `/odom` 的距离与角度误差。 |

### 4.3 完成大车定位、感知与导航验收

- **定位与地图。** 核对 G90 主副天线位置、基线方向和相对 `base_link` 的外参，确认 RTK 定位和航向有效。用现场已知点复核园区地图配准和 `map → odom → base_link`。轮速标定后再校验 EKF 融合效果，每段 TF 保留唯一发布者。
- **毫米波雷达。** 确认型号、供电、接口和安装外参，再核对能否持续输出目标。根据实测输出决定接入的避障层，在场地验证动态障碍响应。
- **车身与规划。** [大车轮廓预览配置](src/songling_navigation/config/large_vehicle_preview.yaml) 暂以车身几何中心为参考，边距为 1.30 米。按实测轮轴参考点、外廓、转弯半径和制动距离复核 Nav2 轮廓、边距与速度限制。先用真实定位和已配准的地图检查路线，再验收单目标、多航点和终点停车。

## 5. 联调顺序和故障定位

1. **先离线检查。** 在测试环境运行地图编辑和样例仿真。应用地图后先点“仅规划”，检查边界、禁行区、目标朝向和窄路净空。用单独的测试目录和实车隔离的 ROS 域。

   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ./start_navigation.sh --preview
   ```

2. **用实车默认入口查看状态。** 运行 `./start_navigation.sh`，网页可查看底盘反馈。有有效的 `map → base_link` 后规划器才会激活。轮组标定后用 `ros2 topic hz /odom` 检查轮速里程计，用 `ros2 run tf2_ros tf2_echo map base_link` 核对定位。
3. **在隔离场地低速验收。** 依次验证直行、左右转向、取消、急停、指令与反馈中断停车、终点停车和单目标导航，再验证多航点及手动继续。确认停车距离和故障响应后，再调整运行档位。测试临时障碍时需要接通并验证实时感知链路。
4. **留下验收记录。** 保留大车驱动和参数版本、接线及外参、地图快照编号、现场测试结果和已知问题。网页诊断可查 `http://127.0.0.1:8080/api/state`，碰撞复盘查数据目录中的 `diagnostics/collision-latest.json`，启动错误查 ROS launch 日志。

本次 183 项测试通过，包括 6 项串口缓冲测试、177 项离线导航测试，覆盖美信帧格式、方向、速度限值、时间戳和里程计保护。已验证双击入口显示实车 CAN 反馈，以及样例地图 3 米目标规划。测试时 G90 串口能打开，未取得有效定位和 `odom → base_link`，实车规划、行驶和停车尚未验收。回归测试在工作区根目录运行。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONPATH="src/songling_navigation:src/nmea_navsat_driver/src${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m pytest -q src/songling_navigation/test/test_offline_*.py src/nmea_navsat_driver/test/test_serial_buffer.py
```

地图操作和配准步骤见 [OFFLINE_NAVIGATION.md](src/songling_navigation/OFFLINE_NAVIGATION.md)。高德语义掩码入口见 [AMAP_MASK.md](src/songling_navigation/AMAP_MASK.md)。
