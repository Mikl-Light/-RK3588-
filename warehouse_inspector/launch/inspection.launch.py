"""warehouse_inspector — 仓库巡检系统一键启动

数据流
------
  rplidar(/scan_raw) ─> scan_filter ─> /scan ─┬─> rf2o_laser_odometry ─> /odom_laser
                                              ├─> slam_toolbox ─> /map_raw + TF
                                              ├─> fusion_node（退化检测）
                                              └─> nav2 局部/全局代价地图
  chassis_bridge ─> /odom（固件磁绝对航向+轮式）+ /imu（陀螺）
  rf2o /odom_laser + 固件 /odom + /imu ─> fusion_node ─> /odom_fused + TF（唯一 odom 源）
  slam_toolbox /map_raw ─> map_despeckle ─> /map ─> nav2 global_costmap.static_layer
  相机 /image_raw ─> inspection_route（到航点后拍照并写巡检报告）
  nav2 /cmd_vel ─> chassis_bridge ─> 底盘串口

TF 树
-----
  map ──slam_toolbox──> odom_fused ──fusion_node──> base_link ──static──> laser
  ⚠ 本车没有 odom 这个坐标系，全部 frame 参数已显式写死在 config/nav2_params.yaml。
  ⚠ 2026-10-22 起 rf2o 不再发 TF（publish_tf:=False）：base_link 只能有一个父节点。
    融合的收益实测：直线 yaw 偏差 −0.37°（含停车 +0.09°），未融合的 /odom 单独 −7.99°。

常用启动方式
------------
  1) 完整系统（含底盘与雷达）
       ros2 launch warehouse_inspector inspection.launch.py

  2) 只起感知与建图，先看地图和 TF 对不对（不动底盘）
       ros2 launch warehouse_inspector inspection.launch.py nav2:=false

  3) 起步即自动巡检
       ros2 launch warehouse_inspector inspection.launch.py autostart:=true

  4) 手动触发一轮巡检（相机、导航都在跑时）
       ros2 service call /inspection_route/start std_srvs/srv/Trigger
       ros2 service call /inspection_route/stop  std_srvs/srv/Trigger

注意：不要把 RViz2 跑在机器人本机上。实测单个 rviz2 会吃掉约 4 个核（8 核机器），
     直接把控制环从 20Hz 拖到 6~9Hz，引发 TF 时间戳外推失败与恢复行为超时。
     请在上位机远程订阅（见项目里的《RViz迁移到WSL2上位机教程》）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def _as_bool(text):
    """把 launch 参数的字符串结果显式转成 bool。

    launch 的字符串替换结果不会自动变成 bool：Substitution 会被原样传给节点。
    数字样式的 'false' 恰好能被 YAML 还原成 false，但依赖这种隐式行为太脆弱，
    而且一旦真的按字符串进来，bool('false') 会是 **True**（危险）。这里显式转换。
    """
    return str(text).strip().lower() in ('1', 'true', 'yes', 'on')

def _as_int(text):
    return int(float(str(text).strip()))

def _nodes(context):
    pkg = get_package_share_directory('warehouse_inspector')
    slam_share = get_package_share_directory('slam_toolbox')

    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    slam_override = os.path.join(pkg, 'config', 'slam_params.yaml')
    slam_defaults = os.path.join(slam_share, 'config', 'mapper_params_online_async.yaml')
    default_route = os.path.join(pkg, 'config', 'waypoints.yaml')
    scan_filter_params = os.path.join(pkg, 'config', 'scan_filter_params.yaml')

    lidar_port = LaunchConfiguration('lidar_port')
    chassis_port = LaunchConfiguration('chassis_port')
    baudrate = _as_int(LaunchConfiguration('baudrate').perform(context))
    dry_run = _as_bool(LaunchConfiguration('dry_run').perform(context))
    autostart = _as_bool(LaunchConfiguration('autostart').perform(context))
    collect_mode = _as_bool(LaunchConfiguration('collect_mode').perform(context))
    route_file = LaunchConfiguration('route_file')
    on_failure = LaunchConfiguration('on_failure')

    perception = [
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            output='screen',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': lidar_port,
                'serial_baudrate': 460800,
                'frame_id': 'laser',
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': 'Standard',
            }],

            remappings=[('scan', 'scan_raw')],
        ),
        Node(
            package='warehouse_inspector',
            executable='scan_filter',
            name='scan_filter',
            output='screen',

            parameters=[scan_filter_params],
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_laser',
            arguments=['--x', '0.13', '--y', '0', '--z', '0.03',
                       '--roll', '0', '--pitch', '0', '--yaw', '3.14159',
                       '--frame-id', 'base_link', '--child-frame-id', 'laser'],
        ),
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom_laser',
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom_laser',

                'publish_tf': False,
                'init_pose_from_topic': '',

                'freq': 8.0,
            }],
        ),

        Node(
            package='odom_fusion',
            executable='fusion_node',
            name='fusion_node',
            output='screen',
            parameters=[{
                'wheel_topic': '/odom',
                'laser_topic': '/odom_laser',
                'imu_topic': '/imu/imu407/data_raw',
                'scan_topic': '/scan',
                'out_topic': '/odom_fused',
                'out_frame': 'odom_fused',
                'base_frame': 'base_link',
                'publish_tf': True,
                'wheel_weight_floor': 0.05,
                'still_anchor_freeze': True,
            }],
        ),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_defaults, slam_override],

            remappings=[('map', 'map_raw')],
        ),
        Node(
            package='warehouse_inspector',
            executable='map_despeckle',
            name='map_despeckle',
            output='screen',
            parameters=[{
                'map_in': '/map_raw',
                'map_out': '/map',
                'occupied_thresh': 65,
                'min_neighbors': 2,
                'passes': 1,
                'fill_holes': False,
            }],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['slam_toolbox'],

                'bond_timeout': 0.0,
            }],
        ),
    ]

    navigation = [
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[nav2_params]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[nav2_params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[nav2_params]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[nav2_params]),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{'autostart': True, 'bond_timeout': 20.0,
                         'node_names': ['planner_server', 'controller_server',
                                        'behavior_server', 'bt_navigator']}],
        ),
    ]

    chassis = [
        Node(
            package='warehouse_inspector',
            executable='chassis_bridge',
            name='chassis_bridge',
            output='screen',
            parameters=[{
                'port': chassis_port,
                'baudrate': baudrate,
                'max_vx': 0.60,
                'max_vy': 0.60,
                'max_wz': 2.00,
                'watchdog_timeout': 0.5,

                'publish_telemetry': True,
                'odom_topic': '/odom',
                'imu_topic': '/imu/imu407/data_raw',
                'dry_run': dry_run,
            }],
        ),
    ]

    inspection = [
        Node(
            package='warehouse_inspector',
            executable='inspection_route',
            name='inspection_route',
            output='screen',
            parameters=[{
                'route_file': route_file,
                'frame_id': 'map',
                'nav_action': 'navigate_to_pose',
                'image_topic': LaunchConfiguration('image_topic'),
                'save_dir': LaunchConfiguration('save_dir'),
                'settle_time': 1.5,
                'max_retries': 1,
                'navigate_timeout': 120.0,
                'on_failure': on_failure,
                'autostart': autostart,
                'start_delay': 8.0,

                'collect_mode': collect_mode,
                'collect_topic': LaunchConfiguration('collect_topic'),
                'collect_file': LaunchConfiguration('collect_file'),

                'auto_heading': True,

                'point_topic': '/waypoint_point',

                'segment_mode': LaunchConfiguration('segment_mode'),
                'straight_step': 0.05,

                'on_obstacle': LaunchConfiguration('on_obstacle'),
                'scan_topic': '/scan',
                'laser_frame': 'laser',
                'obstacle_fov_deg': 60.0,
                'wait_fov_deg': 25.0,
                'clear_distance': 0.55,
                'obstacle_poll_period': 0.3,
                'obstacle_log_period': 10.0,
                'obstacle_wait_timeout': 0.0,

                'use_costmap': True,
                'costmap_topic': '/local_costmap/costmap',
                'clear_costmap_service': '/local_costmap/clear_entirely_local_costmap',
                'corridor_len': 0.60,
                'corridor_half_width': 0.16,
                'max_futile_probes': 6,
            }],
        ),
    ]

    circle = [
        Node(
            package='warehouse_inspector',
            executable='path_follower',
            name='path_follower',
            output='screen',
            parameters=[{
                'frame_id': 'map',

                'click_topic': '/clicked_point',
                'marker_topic': 'path_markers',
                'base_frame': 'base_link',
                'laser_frame': 'laser',
                'scan_topic': '/scan',
                'cmd_vel_topic': '/cmd_vel',

                'linear_vel': 0.20,
                'max_lateral_vel': 0.60,
                'max_forward_vel': 0.15,
                'max_angular_vel': 2.00,
                'control_rate': 20.0,
                'k_theta': 2.0,
                'k_radial': 1.0,
                'counter_clockwise': True,
                'min_radius': 0.15,

                'stop_distance': 0.35,
                'slow_distance': 0.80,
                'sector_inner_deg': 35.0,
                'sector_outer_deg': 145.0,
                'idle_check_sec': 1.5,
                'dry_run': dry_run,
            }],
        ),
    ]

    camera = [
        Node(
            package='warehouse_inspector',
            executable='camera_source',
            name='camera_source',
            output='screen',
            parameters=[{
                'device': LaunchConfiguration('camera_device'),
                'width': 640,
                'height': 480,
                'fps': 15.0,
                'topic': LaunchConfiguration('image_topic'),
                'frame_id': 'camera_link',
            }],
        ),
    ]

    rviz = [
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(pkg, 'rviz', 'inspection_waypoints.rviz')]),
    ]

    return [

        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE',
            os.path.join(pkg, 'config', 'fastdds_large_shm.xml')),
        GroupAction(condition=IfCondition(LaunchConfiguration('perception')),
                    actions=perception),
        GroupAction(condition=IfCondition(LaunchConfiguration('nav2')),
                    actions=navigation),
        GroupAction(condition=IfCondition(LaunchConfiguration('chassis')),
                    actions=chassis),
        GroupAction(condition=IfCondition(LaunchConfiguration('inspection')),
                    actions=inspection),
        GroupAction(condition=IfCondition(LaunchConfiguration('circle')),
                    actions=circle),
        GroupAction(condition=IfCondition(LaunchConfiguration('start_camera')),
                    actions=camera),
        GroupAction(condition=IfCondition(LaunchConfiguration('rviz')),
                    actions=rviz),
    ]

def generate_launch_description():
    pkg = get_package_share_directory('warehouse_inspector')

    return LaunchDescription([
        DeclareLaunchArgument('perception', default_value='true',
                              description='雷达/过滤/激光里程计/SLAM/地图清洗'),
        DeclareLaunchArgument('nav2', default_value='true',
                              description='Nav2 规划与控制'),
        DeclareLaunchArgument('chassis', default_value='true',
                              description='底盘串口桥'),
        DeclareLaunchArgument('inspection', default_value='true',
                              description='航点巡航 + 到点拍照（连点走直线用这个）'),
        DeclareLaunchArgument('circle', default_value='true',
                              description='圆形连续跟随（path_follower）。只想用直线时设 false'),
        DeclareLaunchArgument('segment_mode', default_value='navigate',
                              description='逐点之间怎么走：navigate=nav2 全局规划（多点巡航，会绕障）'
                                          '；straight=严格沿直线（/follow_path，不过全局规划器，遇障不绕）'),
        DeclareLaunchArgument('on_obstacle', default_value='wait',
                              description='straight 模式遇障怎么办：wait=停车等障碍消失后自动继续（默认）；'
                                          'stop=停车并中止整轮巡检；skip=重试后跳过该点继续'),
        DeclareLaunchArgument('start_camera', default_value='false',
                              description='是否启动自带相机源（现场已有 /image_raw 时保持 false）'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='⚠ 只在上位机设 true；机器人本机开会吃满 CPU'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='启动后自动开始一轮巡检'),
        DeclareLaunchArgument('collect_mode', default_value='false',
                              description='RViz 连点收集航点：连点多个后调 ~/start 一次依次跑完。'
                                          '也可运行中切换：ros2 param set /inspection_route collect_mode true'),
        DeclareLaunchArgument('collect_topic', default_value='/goal_pose',
                              description='收集航点用的话题（RViz 的 2D Goal Pose 工具发这个）'),
        DeclareLaunchArgument('collect_file',
                              default_value=os.path.expanduser(
                                  '~/inspection_shots/collected_waypoints.yaml'),
                              description='收集到的航点存这里，可直接当 route_file 复用'),
        DeclareLaunchArgument('on_failure', default_value='skip',
                              choices=['skip', 'abort'],
                              description='单个航点重试仍失败时的策略'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('chassis_port', default_value='/dev/ttyS1'),
        DeclareLaunchArgument('baudrate', default_value='460800'),
        DeclareLaunchArgument('camera_device', default_value='/dev/video1'),
        DeclareLaunchArgument('image_topic', default_value='/image_raw'),
        DeclareLaunchArgument('save_dir',
                              default_value=os.path.expanduser('~/inspection_shots')),
        DeclareLaunchArgument('route_file',
                              default_value=os.path.join(pkg, 'config', 'waypoints.yaml')),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='底盘桥只打印不发串口，用于干跑验证'),

        LogInfo(condition=IfCondition(LaunchConfiguration('rviz')),
                msg='警告：RViz2 跑在本机会占用约 4 个 CPU 核，请确认这是上位机而不是机器人'),

        OpaqueFunction(function=_nodes),
    ])
