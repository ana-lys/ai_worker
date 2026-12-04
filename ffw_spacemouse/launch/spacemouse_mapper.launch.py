import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import launch_ros.parameter_descriptions
from ament_index_python.packages import get_package_share_directory

def get_joint_limits_from_urdf():
    defaults = {
        'arm_lower_limits': [-3.14, -3.14, -3.14, -2.9361, -3.14, -1.57, -1.5804, 0.0],
        'arm_upper_limits': [3.14, 0.1, 3.14, 1.0786, 3.14, 1.57, 1.8201, 1.1],
    }
    return defaults # Simplified for now

def generate_launch_description():
    joint_limits = get_joint_limits_from_urdf()
    
    target_arm_arg = DeclareLaunchArgument('target_arm', default_value='right', description='Target arm: left or right')
    device_id_arg = DeclareLaunchArgument('device_id', default_value='0', description='Device ID integer (e.g., 0 for /dev/input/js0)')

    use_teleop_core_arg = DeclareLaunchArgument(
        'use_teleop_core', default_value='false',
        description='Send the EE goal (native frame) to teleop_core instead of the solver.')
    block_sideways_arg = DeclareLaunchArgument(
        'block_sideways', default_value='false',
        description='Wind-up guard clamps the goal lead only along the push (blocked arm stops, no sideways slide).')
    teleop_frame_arg = DeclareLaunchArgument(
        'teleop_frame', default_value='base_link',
        description='EE goal frame: base_link (joy_hand) or marker_frame (joy_hand_marker).')
    left_ctrl_override_enabled_arg = DeclareLaunchArgument(
        'left_ctrl_override_enabled', default_value='false',
        description='Enable the left-controller continuous override on the right arm: '
                    'trigger scales SpaceMouse speed, grip re-levels roll/yaw to zero. '
                    'Independent of the 2-handed trigger+grip engage/track gesture, which '
                    'always stays active regardless of this flag. Default off.')

    return LaunchDescription([
        target_arm_arg,
        device_id_arg,
        left_ctrl_override_enabled_arg,
        use_teleop_core_arg,
        teleop_frame_arg,
        block_sideways_arg,
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            namespace=LaunchConfiguration('target_arm'),
            parameters=[{
                'device_id': launch_ros.parameter_descriptions.ParameterValue(LaunchConfiguration('device_id'), value_type=int),
                'deadzone': 0.0,
                'autorepeat_rate': 100.0,
            }]
        ),
        Node(
            package='ffw_spacemouse',
            executable=PythonExpression(
                ["'joy_hand_marker' if '", LaunchConfiguration('teleop_frame'),
                 "' == 'marker_frame' else 'joy_hand'"]),
            name='joy_hand',
            namespace=LaunchConfiguration('target_arm'),
            output='screen',
            parameters=[{
                'target_arm': LaunchConfiguration('target_arm'),
                'pos_step': 0.005,
                'rot_step': 0.025,
                'publish_rate_hz': 100.0,
                'trans_sensitivity': 1.5,
                'rot_sensitivity': 1.0,
                'reference_frame': 'global',
                'axis_x': 1,
                'axis_y': 0,
                'axis_z': 2,
                'axis_roll': 4,
                'axis_pitch': 3,
                'axis_yaw': 5,
                'invert_x': False,
                'invert_y': False,
                'invert_z': False,
                'invert_roll': False,
                'invert_pitch': False,
                'invert_yaw': False,
                'ee_orientation_slack_deg': 1.0,
                'block_sideways': launch_ros.parameter_descriptions.ParameterValue(LaunchConfiguration('block_sideways'), value_type=bool),
                'use_teleop_core': launch_ros.parameter_descriptions.ParameterValue(LaunchConfiguration('use_teleop_core'), value_type=bool),
                'left_ctrl_override_enabled': launch_ros.parameter_descriptions.ParameterValue(LaunchConfiguration('left_ctrl_override_enabled'), value_type=bool),
                **joint_limits,
            }]
        ),
    ])
