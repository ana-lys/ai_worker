#!/usr/bin/env python3
#
# Copyright 2025 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Authors: Sungho Woo, Woojin Wie, Wonho Yun
#
# Modified for FFW_SG2SMTM variant:
#   - Replaces RH-P12-RN-A gripper with XM430-W350 on the RIGHT arm only
#   - Left arm keeps RH-P12-RN-A gripper (ID 38, unchanged)
#   - Total: 22 joints
#   - Uses ffw_sg2_smtm URDF/ros2_control tree
#

import os
import importlib.util

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import AndSubstitution
from launch.substitutions import Command
from launch.substitutions import FindExecutable
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _detect_head_camera_label():
    """'OAK-D' / 'D435' / 'ZED' / None -- the same USB detection that
    ffw_stream's unified_stream_launch.py uses for rgb_source:=auto."""
    path = os.path.join(get_package_share_directory('ffw_stream'), 'launch',
                        'unified_stream_launch.py')
    spec = importlib.util.spec_from_file_location('ffw_unified_stream_launch', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod._detect_head_camera()[0]


# D435 mount relative to camera_calibration_link (an OPTICAL frame: x right,
# y down, z forward, at the old ZED-M centre). Nominal was the RGB lens centred
# there, pitched 15 deg nose-down = roll -15 deg about optical x.
# Calibrated 2026-10-12 (camera re-seated after its IMU calibration) with
# ffw_depthai head_cam_calib_capture.py --solve over 418 still samples: 120 grid
# samples (7 base placements x 3 lift heights x 3x3 head grid; fixed-base head
# sweeps pin the translation) + a 298-step walk (lift +-10 cm through the IK
# solver's qpos rail), every tag corner, per-sample head play modelled (tilt
# about head_joint1 / pan about head_joint2 through their pivots) and D435i
# gravity: 0.77 px RMS. Variants (no IMU / grid only) agree within ~5 mm and
# ~0.3 deg; without the play model pitch/yaw move ~1 deg and RMS is 1.86 px.
# The mount is the average pose: per-pose head play (tilt ~1 deg) remains.
# Solve: ~/head_cam_calib/head_cam_calib_20261012_grid_walk_imu_solve.json
# (previous, 2026-10-09: x -0.016554 y 0.003038 z 0.031490, roll -0.275189
# pitch -0.010889 yaw 0.016625).
D435_HEAD_CAM_TF = ['--x', '-0.025010', '--y', '0.014366', '--z', '0.027202',
                    '--roll', '-0.250984', '--pitch', '0.007043', '--yaw', '0.032441']


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('start_rviz', default_value='false',
                              description='Whether to execute rviz2'),
        DeclareLaunchArgument('use_sim', default_value='false',
                              description='Start robot in Gazebo simulation.'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='Use mock hardware mirroring command.'),
        DeclareLaunchArgument('mock_sensor_commands', default_value='false',
                              description='Enable mock sensor commands.'),
        DeclareLaunchArgument('port_name', default_value='/dev/follower',
                              description='Port name for hardware connection.'),
        DeclareLaunchArgument('head_cam_imu_calib', default_value='',
                              description='Mount solve json (head_cam_calib_capture.py --solve) '
                                          'enabling the IMU head-tilt correction of /head_camera_tf'),
        DeclareLaunchArgument('launch_cameras', default_value='true',
                              description='Whether to launch cameras.'),
        DeclareLaunchArgument('launch_lidar', default_value='true',
                              description='Whether to launch lidar.'),
        DeclareLaunchArgument('init_position', default_value='false',
                              description='Whether to launch the init_position node.'),
        DeclareLaunchArgument('model', default_value='ffw_sg2_smtm',
                              description='Robot model name.'),
        DeclareLaunchArgument('use_head_eef_tracker', default_value='false',
                              description='Whether to launch the head EEF tracker node.'),
        DeclareLaunchArgument(
            'init_position_file',
            default_value='ffw_sg2_smtm_initial_positions.yaml',
            description='Initial position file.'),
        DeclareLaunchArgument(
            'ros2_control_type',
            default_value='ffw_sg2_smtm',
            description='Type of ros2_control',
        ),
        DeclareLaunchArgument(
            'launch_rf2o',
            default_value='false',
            description='Whether to launch rf2o laser odometry',
        ),
        DeclareLaunchArgument(
            'launch_ekf',
            default_value='false',
            description='Whether to launch the map-frame EKF (odom + ICP correction) -- '
                        'off by default since scan_to_map_icp is also off by default '
                        '(not currently needed); does not affect the separate '
                        'marker-frame EKF (launch_marker_ekf)',
        ),
        DeclareLaunchArgument(
            'launch_marker_ekf',
            default_value='true',
            description='Whether to launch the AprilTag marker-frame EKF fusion '
                        '(marker_pose_corrector + robot_localization ekf_node), '
                        'for the teleop global limit-profile feature. Only runs '
                        'when launch_cameras is also true (needs the OAK-D tags)',
        ),
        # --- NEW ARGUMENTS FOR UDP STREAMER ---
        DeclareLaunchArgument('dest_ip', default_value='192.168.0.241',
                              description='Destination IP for UDP Streamer'),
        DeclareLaunchArgument('base_port', default_value='9000',
                              description='Base UDP port for UDP Streamer'),
        DeclareLaunchArgument('use_h264', default_value='true',
                              description='OAK-D codec: true=H264 Baseline (default), false=MJPEG'),
        DeclareLaunchArgument('color_exposure', default_value='27830',
                              description='Fixed color exposure (us) for both D405 RGB streams; '
                                          'disables auto-exposure and auto white balance'),
        DeclareLaunchArgument('color_wb', default_value='3000',
                              description='Fixed manual white balance (K) for the right D405 RGB; '
                                          '0 = leave SDK default white balance (AWB stays off)'),
        DeclareLaunchArgument('stream_to_server', default_value='false',
                              description='If true, stream all cameras to the AI server 192.168.0.249 '
                                          'instead of dest_ip (default 192.168.0.241)'),
        DeclareLaunchArgument('dual_rgb_no_depth', default_value='false',
                              description='Disable D405 depth capture/transmission (both cameras stay '
                                          'RGB-only). Default false: both D405s stream RGB (MJPEG) + '
                                          'lossless Z16 depth (zstd) at 480x270@15. The D405 USB2 bus is '
                                          'shared with the Dynamixel controller (FT4232H); set true if '
                                          'BULK_READ_FAIL/joint_states dropouts reappear.'),
        DeclareLaunchArgument('lan_dds', default_value='true',
                              description='Keep DDS on the LAN path through the robot router (DMZ) '
                                          'with config/ffw_sg2_smtm/fastdds_robot_lan.xml, off '
                                          'tailscale. The PC needs the route 192.168.6.0/24 via '
                                          '192.168.0.157 and ffw_agent/config/fastdds_pc_lan.xml. false = Fast DDS '
                                          'defaults (or an already exported '
                                          'FASTRTPS_DEFAULT_PROFILES_FILE).'),
    ]

    # Set before any node starts so every process of this bringup (and its includes) uses it.
    lan_dds_profile = SetEnvironmentVariable(
        'FASTRTPS_DEFAULT_PROFILES_FILE',
        os.path.join(get_package_share_directory('ffw_bringup'),
                     'config', 'ffw_sg2_smtm', 'fastdds_robot_lan.xml'),
        condition=IfCondition(LaunchConfiguration('lan_dds')),
    )

    start_rviz = LaunchConfiguration('start_rviz')
    use_sim = LaunchConfiguration('use_sim')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    mock_sensor_commands = LaunchConfiguration('mock_sensor_commands')
    port_name = LaunchConfiguration('port_name')
    launch_cameras = LaunchConfiguration('launch_cameras')
    launch_lidar = LaunchConfiguration('launch_lidar')
    init_position = LaunchConfiguration('init_position')
    model = LaunchConfiguration('model')
    use_head_eef_tracker = LaunchConfiguration('use_head_eef_tracker')
    init_position_file = LaunchConfiguration('init_position_file')
    ros2_control_type = LaunchConfiguration('ros2_control_type')
    launch_rf2o = LaunchConfiguration('launch_rf2o')
    launch_ekf = LaunchConfiguration('launch_ekf')
    launch_marker_ekf = LaunchConfiguration('launch_marker_ekf')
    dest_ip = LaunchConfiguration('dest_ip')
    base_port = LaunchConfiguration('base_port')
    use_h264 = LaunchConfiguration('use_h264')
    color_exposure = LaunchConfiguration('color_exposure')
    color_wb = LaunchConfiguration('color_wb')
    stream_to_server = LaunchConfiguration('stream_to_server')
    dual_rgb_no_depth = LaunchConfiguration('dual_rgb_no_depth')

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        PathJoinSubstitution([FindPackageShare('ffw_description'),
                              'urdf',
                              model,
                              'ffw_sg2_smtm.urdf.xacro']),
        ' ',
        'use_sim:=', use_sim,
        ' ',
        'use_mock_hardware:=', use_mock_hardware,
        ' ',
        'mock_sensor_commands:=', mock_sensor_commands,
        ' ',
        'port_name:=', port_name,
        ' ',
        'model:=', model,
        ' ',
        'init_position_file:=', init_position_file,
        ' ',
        'ros2_control_type:=', ros2_control_type,
    ])

    controller_manager_config = PathJoinSubstitution([
        FindPackageShare('ffw_bringup'), 'config', model,
        'ffw_sg2_smtm_ai_hardware_controller.yaml'
    ])
    rviz_config_file = PathJoinSubstitution([
        FindPackageShare('ffw_description'), 'rviz', 'ffw_sg2.rviz'
    ])

    robot_description = {'robot_description': robot_description_content}

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controller_manager_config],
        output='both',
        condition=UnlessCondition(use_sim),
    )

    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description, {'use_sim_time': use_sim}],
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen',
        condition=IfCondition(start_rviz)
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    robot_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            '--controller-ros-args',
            '-r /arm_l_controller/joint_trajectory:='
            '/leader/joint_trajectory_command_broadcaster_left/joint_trajectory',
            '--controller-ros-args',
            '-r /arm_r_controller/joint_trajectory:='
            '/leader/joint_trajectory_command_broadcaster_right/joint_trajectory',
            '--controller-ros-args',
            '-r /head_controller/joint_trajectory:='
            '/leader/joystick_controller_left/joint_trajectory',
            '--controller-ros-args',
            '-r /lift_controller/joint_trajectory:='
            '/leader/joystick_controller_right/joint_trajectory',
            'arm_l_controller',
            'arm_r_controller',
            'head_controller',
            'lift_controller',
            'ffw_robot_manager'
        ],
        parameters=[robot_description],
    )

    swerve_steering_initial_position_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['swerve_steering_initial_position_controller'],
        parameters=[robot_description],
        condition=IfCondition(init_position),
    )

    swerve_steering_initial_position_unspawner = Node(
        package='controller_manager',
        executable='unspawner',
        arguments=['swerve_steering_initial_position_controller'],
        output='screen',
    )

    swerve_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['swerve_drive_controller'],
        parameters=[robot_description],
        output='screen',
    )

    swerve_drive_spawner_direct = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['swerve_drive_controller'],
        parameters=[robot_description],
        output='screen',
        condition=UnlessCondition(init_position),
    )

    swerve_drive_spawner_delayed = TimerAction(
        period=5.0,
        actions=[swerve_drive_spawner],
    )

    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node]
        )
    )

    trajectory_params_file = PathJoinSubstitution([
        FindPackageShare('ffw_bringup'),
        'config',
        model,
        init_position_file,
    ])

    joint_trajectory_executor_left = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='arm_l_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )
    joint_trajectory_executor_right = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='arm_r_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )
    joint_trajectory_executor_head = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='head_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )
    joint_trajectory_executor_lift = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='lift_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
    )
    joint_trajectory_executor_swerve_steering = Node(
        package='ffw_bringup',
        executable='joint_trajectory_executor',
        name='swerve_steering_joint_trajectory_executor',
        parameters=[trajectory_params_file],
        output='screen',
        condition=IfCondition(init_position),
    )

    init_position_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=robot_controller_spawner,
            on_exit=[
                joint_trajectory_executor_left,
                joint_trajectory_executor_right,
                joint_trajectory_executor_head,
                joint_trajectory_executor_lift,
                joint_trajectory_executor_swerve_steering
            ]
        ),
        condition=IfCondition(init_position)
    )

    swerve_controller_switch_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_trajectory_executor_swerve_steering,
            on_exit=[
                swerve_steering_initial_position_unspawner,
                swerve_drive_spawner_delayed
            ]
        ),
        condition=IfCondition(init_position)
    )

    bringup_launch_dir = PathJoinSubstitution([FindPackageShare('ffw_bringup'), 'launch'])

    # --- CHANGED: UDP Streamer instead of ROS2 camera node ---
    stream_launch_dir = PathJoinSubstitution([FindPackageShare('ffw_stream'), 'launch'])
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([stream_launch_dir,
                                                            'unified_stream_launch.py'])),
        launch_arguments={
            'dest_ip': dest_ip,
            'base_port': base_port,
            # Raw NV12 + host-CPU x264 (depthai_720p_udp_streamer), not the
            # on-device HW encoder: the AprilTag board-pose tap needs the raw
            # frame in hand, which the HW-encode path never has (it only ever
            # sees the already-compressed bitstream).
            # auto: whichever head camera is on USB (OAK-D > D435 > ZED), all
            # 1280x720 at 'fps'. An OAK-D still gets oakd_lite_720p (raw NV12
            # + host x264, above); a D435 goes to 9100 instead of 9110.
            'rgb_source': 'auto',
            # Revamp: everything 15Hz, no more 30Hz anywhere (OAK-D + both
            # D405s) -- halves camera USB/CPU load system-wide.
            'fps': '15',
            'use_h264': use_h264,
            'color_exposure': color_exposure,
            'color_wb': color_wb,
            'stream_to_server': stream_to_server,
            # Both D405s enabled: at 15Hz, both-RGB+both-depth (~19.4 MB/s)
            # is comfortably under the old 30fps legacy default (~30.5 MB/s)
            # in raw byte-count terms -- but that USB2 bus is shared with the
            # Dynamixel controller (FT4232H). BULK_READ_FAIL / joint_states
            # dropouts were once blamed on depth contention there (the
            # 2026-09-25 fault was later traced to the right gripper ID 8
            # link), so depth is on by default again; pass
            # dual_rgb_no_depth:=true to go back to RGB-only.
            'disable_left_d405': 'false',
            'dual_rgb_no_depth': dual_rgb_no_depth,
        }.items(),
        condition=IfCondition(launch_cameras)
    )

    camera_timer_20s = TimerAction(period=20.0, actions=[camera_launch],
                                   condition=IfCondition(init_position))
    camera_timer_10s = TimerAction(period=10.0, actions=[camera_launch],
                                   condition=UnlessCondition(init_position))

    # The OAK-D head camera sits at the center of the ZED-M module, i.e. the
    # midpoint of the left/right optical frames -- that nominal mount offset
    # (ZED left optical frame shifted +31.5 mm in x, identity rotation) now
    # lives in the URDF as camera_calibration_link (see
    # ffw_follower_body.xacro's zedm block). This transform is the small
    # residual correction on top of that, solved from an AprilTag-board
    # head-sweep calibration (least-squares over ~140 samples spanning
    # head_joint1/2, condition number ~10, residual RMS ~0.2cm after
    # outlier removal) -- re-run
    # ffw_depthai/scripts/sweep_and_solve_camera_calibration.py to redo it if
    # the board or camera mount ever changes.
    # head_camera_frame mount follows the head camera actually on USB: the
    # OAK-D keeps its calibrated residual above; a D435 gets its nominal mount.
    head_cam_label = _detect_head_camera_label()
    if head_cam_label == 'D435':
        head_cam_tf_args = D435_HEAD_CAM_TF
    else:
        head_cam_tf_args = ['--x', '-0.006335', '--y', '-0.007832', '--z', '0.016026',
                            '--roll', '0.013260', '--pitch', '-0.001668', '--yaw', '0.006747']
    print(f'[bringup] head camera on USB: {head_cam_label} -> head_camera_frame '
          f'{" ".join(head_cam_tf_args)}')
    oakd_cam_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'camera_calibration_link',
                   '--child-frame-id', 'head_camera_frame'] + head_cam_tf_args,
        output='screen',
        condition=IfCondition(launch_cameras),
    )

    # Actively republish the resolved head_camera_frame -> control-frame
    # transform on a topic, so the AI worker converts detections into the frame
    # the robot is controlled in. Must be a topic message, NOT a TF broadcast:
    # head_camera_frame already has a static parent above.
    # control_frame: 'base_link' -- robot-fixed frame. base_link ->
    # head_camera_frame is resolved purely from the robot model + head joint
    # states, so the transform is always available and is clean to hand to a
    # client: camera frame -> robot base_link (p_base = M * p_camera).
    head_camera_tf_bridge_node = Node(
        package='ffw_bringup',
        executable='head_camera_tf_bridge',
        name='head_camera_tf_bridge',
        parameters=[{
            'control_frame': 'base_link',
            'camera_frame': 'head_camera_frame',
            'update_rate': 30.0,
            # head_cam_calib_capture.py --solve *_solve.json: IMU tilt correction of
            # /head_camera_tf for the head play ('' = off)
            'imu_calib_file': LaunchConfiguration('head_cam_imu_calib'),
        }],
        output='screen',
        condition=IfCondition(launch_cameras),
    )

    # Lidar launch include
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([bringup_launch_dir,
                                                            'lidar_dual.launch.py'])),
        condition=IfCondition(launch_lidar)
    )

    lidar_timer_20s = TimerAction(period=20.0, actions=[lidar_launch],
                                  condition=IfCondition(init_position))
    lidar_timer_10s = TimerAction(period=10.0, actions=[lidar_launch],
                                  condition=UnlessCondition(init_position))

    head_eef_tracker_node = Node(
        package='ffw_bringup',
        executable='head_eef_tracker',
        output='screen',
        condition=IfCondition(use_head_eef_tracker),
    )

    ffw_laser_filter_node = Node(
        package='ffw_utilities',
        executable='ffw_laser_filter_node',
        output='screen',
        parameters=[{
            'left_min_x': -0.5,
            'left_max_x': 0.4,
            'left_min_y': -0.6,
            'left_max_y': 0.2,
            'right_min_x': -0.5,
            'right_max_x': 0.4,
            'right_min_y': -0.2,
            'right_max_y': 0.6,
            'target_frame': 'base_link'
        }]
    )

    dual_laser_merger_node = Node(
        package='dual_laser_merger',
        executable='dual_laser_merger_node',
        output='screen',
        parameters=[{
            'laser_1_topic': '/scan_left',
            'laser_2_topic': '/scan_right',
            'merged_scan_topic': '/scan',
            'merged_cloud_topic': '/scan_cloud',
            'target_frame': 'base_link',
            'angle_min': -3.141592654,
            'angle_max': 3.141592654,
            'angle_increment': 0.006544985,
            'scan_time': 0.1,
            'range_min': 0.05,
            'range_max': 20.0,
            'use_inf': True,
            'tolerance': 0.05,
            'queue_size': 10,
            'enable_shadow_filter': True,
            'enable_average_filter': True,
        }]
    )

    odom_launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('ffw_odom'),
                                                            'launch',
                                                            'odom.launch.py'])),
        launch_arguments={
            'use_ekf': launch_ekf,
            'launch_rf2o': launch_rf2o
        }.items(),
        condition=IfCondition(launch_lidar)
    )

    odom_launch_delayed = TimerAction(
        period=7.0,
        actions=[odom_launch_include]
    )

    # Marker-frame EKF (marker_pose_corrector + robot_localization ekf_node):
    # fuses the ~4-5 Hz AprilTag marker-board detection with continuous
    # /odom into a smooth marker_frame <-> base_link TF, consumed by the
    # teleop CLI/mapper's "global limit profile" feature. Independent of the
    # lidar/map localization stack above -- gated on launch_marker_ekf, and
    # on launch_cameras since the head camera's board tap is its only marker source.
    marker_ekf_launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('ffw_odom'),
                                                            'launch',
                                                            'marker_ekf.launch.py'])),
        condition=IfCondition(AndSubstitution(launch_cameras, launch_marker_ekf))
    )

    marker_ekf_launch_delayed = TimerAction(
        period=8.0,
        actions=[marker_ekf_launch_include]
    )

    return LaunchDescription(
        declared_arguments + [
            lan_dds_profile,
            control_node,
            robot_state_pub_node,
            joint_state_broadcaster_spawner,
            delay_rviz_after_joint_state_broadcaster_spawner,
            robot_controller_spawner,
            swerve_steering_initial_position_spawner,
            swerve_drive_spawner_direct,
            init_position_event_handler,
            swerve_controller_switch_event_handler,
            camera_timer_20s,
            camera_timer_10s,
            oakd_cam_static_tf,
            head_camera_tf_bridge_node,
            lidar_timer_20s,
            lidar_timer_10s,
            head_eef_tracker_node,
            ffw_laser_filter_node,
            dual_laser_merger_node,
            odom_launch_delayed,
            marker_ekf_launch_delayed,
        ]
    )
