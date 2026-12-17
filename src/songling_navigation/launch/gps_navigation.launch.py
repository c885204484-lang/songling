import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import FileContent, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def validate_mxes(context):
    if not LaunchConfiguration('mxes_interface').perform(context):
        return
    if (IfCondition(LaunchConfiguration('use_hunter_base')).evaluate(context)
            or not IfCondition(LaunchConfiguration('use_offline_map')).evaluate(context)
            or IfCondition(LaunchConfiguration('offline_enable_motion')).evaluate(context)):
        raise ValueError('MXES 联调要求关闭 Hunter、启用离线地图并关闭运动')


def generate_launch_description():
    pkg_dir = get_package_share_directory('songling_navigation')
    use_hunter_base = LaunchConfiguration('use_hunter_base')
    robot_desc = ParameterValue(
        FileContent(LaunchConfiguration('robot_description_file')), value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument('gps_port', default_value='/dev/wheeltec_gnss',
                              description='GPS serial device'),
        DeclareLaunchArgument('gps_baud', default_value='115200',
                              description='GPS serial baud rate'),
        DeclareLaunchArgument('use_offline_map', default_value='False',
                              description='Use the local annotation workbench and constrained Nav2'),
        DeclareLaunchArgument(
            'use_hunter_base', default_value='True',
            description='Start the Hunter chassis driver. Set false for bench setup or an external base driver.',
        ),
        DeclareLaunchArgument(
            'robot_description_file', default_value=os.path.join(pkg_dir, 'urdf', 'songling.urdf'),
            description='URDF file with the vehicle sensor frames and mounting offsets.',
        ),
        DeclareLaunchArgument('use_lidar', default_value=PythonExpression([
            "'False' if '", LaunchConfiguration('use_offline_map'),
            "'.lower() == 'true' else 'True'",
        ]), description='Enable lidar; offline map navigation defaults to GPS and wheel odometry without lidar'),
        DeclareLaunchArgument('offline_map', default_value='', description='Original map YAML in the GPS map frame'),
        DeclareLaunchArgument('offline_store', default_value=os.path.expanduser('~/.local/share/songling/offline_maps/xidian_hangzhou_lvxuelu177')),
        DeclareLaunchArgument('offline_enable_motion', default_value='False'),
        DeclareLaunchArgument('mxes_interface', default_value='',
                              description='SocketCAN interface for read-only MXES feedback'),
        DeclareLaunchArgument('start_gps_driver', default_value='True'),
        OpaqueFunction(function=validate_mxes),
        DeclareLaunchArgument(
            'offline_params_file', default_value=os.path.join(pkg_dir, 'config', 'offline_nav2.yaml'),
            description='Nav2 parameter file for offline map navigation.',
        ),
        DeclareLaunchArgument('offline_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('offline_port', default_value='8080'),
        DeclareLaunchArgument(
            'use_amap_mask',
            default_value='True',
            description='Publish the Amap semantic keepout mask for Nav2',
        ),
        DeclareLaunchArgument(
            'amap_mask_params',
            default_value=os.path.join(pkg_dir, 'config', 'amap_keepout_mask.yaml'),
            description='Parameter file for the Amap keepout mask node',
        ),
        # ==========================================
        # 1. 底盘
        # ==========================================
        LogInfo(msg="\n🟢 [1/8] 启动模块: AgileX Hunter SE 底盘驱动...",
                condition=IfCondition(use_hunter_base)),
        LogInfo(msg="\n[1/8] 跳过 Hunter 底盘驱动。",
                condition=UnlessCondition(use_hunter_base)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('hunter_base'), 'launch', 'hunter_base.launch.py',
            ])),
            condition=IfCondition(use_hunter_base),
        ),
        
        # ==========================================
        # 2. GPS驱动
        # ==========================================
        LogInfo(msg="\n🛰️ [2/8] 启动模块: 轮趣双天线 RTK GPS...",
                condition=IfCondition(LaunchConfiguration('start_gps_driver'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('wheeltec_gps_driver'), 'launch',
                            'wheeltec_dual_rtk_driver_nmea.launch.py')
            ),
            condition=IfCondition(LaunchConfiguration('start_gps_driver')),
            launch_arguments={
                'port': LaunchConfiguration('gps_port'),
                'baud': LaunchConfiguration('gps_baud'),
            }.items()
        ),
        
        # ==========================================
        # 3. 雷达
        # ==========================================
        LogInfo(msg="\n🛸 [3/8] 启动模块: 宇树 3D 激光雷达...",
                condition=IfCondition(LaunchConfiguration('use_lidar'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('unitree_lidar_ros2'), 'launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('use_lidar')),
        ),
        
        # ==========================================
        # 4. 机器人状态发布器 (替代原有的静态TF)
        # ==========================================
        LogInfo(msg="\n📐 [4/8] 启动模块: Robot State Publisher (加载 URDF 刚体蓝图)..."),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),
        # ==========================================
        # 4.5. 启动格式转换插头 (将 /gps/pose 转为 /rtk/imu)
        # ==========================================
        LogInfo(msg="\n🔄 [4.5/8] 启动模块: RTK航向转IMU适配器..."),
        Node(
            package='songling_navigation',      
            executable='pose_to_imu.py',     
            name='pose_to_imu_node',
            output='screen'
        ),

        # ==========================================
        # 5. NavSatTransform (GPS投影)
        # ==========================================
        LogInfo(msg="\n🌍 [5/8] 启动模块: NavSatTransform (GPS经纬度转平面坐标)..."),
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            output='screen',
            parameters=[
                os.path.join(pkg_dir, 'config', 'navsat_transform.yaml'),
                {'use_sim_time': False}
            ],
            remappings=[
                ('imu', '/rtk/imu'),
                ('gps/fix', '/gps/fix'),
                ('odometry/filtered', '/odometry/global'),
                ('odometry/gps', '/odometry/gps'),
                ('odometry/filtered', '/odometry/local'),
            ]
        ),
        
        # 将3D压缩到2D
        LogInfo(msg="\n🔪 [5.5/8] 启动模块: 3D点云转2D激光护盾切片...",
                condition=IfCondition(LaunchConfiguration('use_lidar'))),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan_node',
            condition=IfCondition(LaunchConfiguration('use_lidar')),
            remappings=[
                ('cloud_in', '/unilidar/cloud'),   
                ('scan', '/scan')                  
            ],
            parameters=[
                os.path.join(pkg_dir, 'config', 'pc_to_scan.yaml'),
                # At 0.1 m local resolution, 0.025 rad rays leave gaps beyond
                # about 4 m. Old hits can survive between clearing rays even
                # after the scanner reports open space. Cover the 12 m window.
                {'angle_increment': ParameterValue(PythonExpression([
                    "0.005 if '", LaunchConfiguration('use_offline_map'),
                    "'.lower() == 'true' else 0.025",
                ]), value_type=float)},
            ]
        ),
        
        # ==========================================
        # 6. 局部EKF
        # ==========================================
        LogInfo(msg="\n🧠 [6/8] 启动模块: 局部 EKF 滤波器 (里程计+IMU)..."),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node_odom',
            output='screen',
            parameters=[
                PythonExpression(["'", pkg_dir, "/config/ekf_odom.yaml' if '",
                                  LaunchConfiguration('use_lidar'), "'.lower() == 'true' else '",
                                  pkg_dir, "/config/ekf_odom_no_lidar.yaml'"]),
                {'use_sim_time': False}
            ],
            remappings=[('odometry/filtered', '/odometry/local')],
        ),
        
        # ==========================================
        # 7. 全局EKF
        # ==========================================
        LogInfo(msg="\n🌐 [7/8] 启动模块: 全局 EKF 滤波器 (融合GPS)..."),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node_map',
            output='screen',
            parameters=[
                PythonExpression(["'", pkg_dir, "/config/ekf_map.yaml' if '",
                                  LaunchConfiguration('use_lidar'), "'.lower() == 'true' else '",
                                  pkg_dir, "/config/ekf_map_no_lidar.yaml'"]),
                {'use_sim_time': False}
            ],
            remappings=[('odometry/filtered', '/odometry/global')],
        ),

        # ==========================================
        # 7.5. 高德语义掩码（水域/绿化/田径场/主干道禁行）
        # ==========================================
        LogInfo(msg="\n🌊 [7.5/8] 启动模块: 高德掩码地图 (Nav2 KeepoutFilter)..."),
        Node(
            package='songling_navigation',
            executable='amap_keepout_mask.py',
            name='amap_keepout_mask',
            output='screen',
            parameters=[
                LaunchConfiguration('amap_mask_params'),
                {'use_sim_time': False}
            ],
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('use_amap_mask'), "'.lower() == 'true' and '",
                LaunchConfiguration('use_offline_map'), "'.lower() != 'true'",
            ])),
        ),

        # ==========================================
        # 8. Nav2 大脑
        # ==========================================
        LogInfo(msg="\n🚀 [8/8] 启动模块: Nav2 自动驾驶导航大脑 (工厂模式)..."),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
            ),
            condition=UnlessCondition(LaunchConfiguration('use_offline_map')),
            launch_arguments={
                'use_sim_time': 'False',
                'autostart': 'True',
                # 'params_file': os.path.join(pkg_dir, 'config', 'nav2_official_base_mppi_chd.yaml')
                
                'params_file': os.path.join(pkg_dir, 'config', '2026-08-06-1.yaml')

                # 'params_file': os.path.join(pkg_dir, 'config', 'nav2_official_base_GD.yaml')
                # 'params_file': os.path.join(pkg_dir, 'config', 'nav2_official_base_new_sph.yaml')
            }.items()
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'offline_navigation.launch.py')),
            condition=IfCondition(LaunchConfiguration('use_offline_map')),
            launch_arguments={
                'map': LaunchConfiguration('offline_map'),
                'store': LaunchConfiguration('offline_store'),
                'enable_motion': LaunchConfiguration('offline_enable_motion'),
                'params_file': LaunchConfiguration('offline_params_file'),
                'mxes_interface': LaunchConfiguration('mxes_interface'),
                'host': LaunchConfiguration('offline_host'),
                'port': LaunchConfiguration('offline_port'),
                'odom_topic': '/odometry/local',
                'use_lidar': LaunchConfiguration('use_lidar'),
                'demo': 'false',
            }.items(),
        ),
        
        LogInfo(msg="\n✅✅✅ [系统就绪] 所有核心组件调度完毕，等待各节点自检... ✅✅✅\n")
    ])
