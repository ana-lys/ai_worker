from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rgb_source', default_value='auto',
                              description='Head camera: auto (default; detected by UDP port -- OAK-D 720p on 9110, '
                                          'D435 on 9100), or force zedm, d435, oakd_lite (1080p fallback on 9100), '
                                          'oakd_lite_720p, oakd_lite_720p_hw, oakd_lite_720p_mjpeg'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('oakd_codec', default_value='h264',
                              description='OAK-D codec: h264 (default, H264-Baseline zero-lag) or mjpeg (zero-latency)'),
        DeclareLaunchArgument('d435_codec', default_value='mjpeg',
                              description='D435 head stream (9100) codec: mjpeg (default) or h264 -- '
                                          'must match the streamer d435_codec'),
        DeclareLaunchArgument('rs_codec', default_value='mjpeg',
                              description='D405 RGB + depth codec: mjpeg (default, zero-latency) or h264 -- '
                                          'must match the streamer d405_codec'),
        DeclareLaunchArgument('depth_codec', default_value='zstd',
                              description='D405 depth: zstd (default) or raw = lossless 16-bit Z16 over UDP '
                                          '(16UC1 on depth/image_rect_raw + 32FC1 depth/image_meters); '
                                          'mjpeg8 = legacy 8-bit curve over rs_codec. Must match the streamer.'),
        DeclareLaunchArgument('oakd_720p_video_port', default_value='9110',
                              description='OAK-D 720p stream video port (telemetry = +200)'),
        DeclareLaunchArgument('dual_rgb_no_depth', default_value='false',
                              description='Match the sender D405 profile: depth ports not opened '
                                          '(both D405s are always RGB regardless of this flag). Set '
                                          'true when receiving from a sender with depth disabled.'),
        DeclareLaunchArgument('disable_left_d405', default_value='false',
                              description='Match the sender D405 profile: the left D405 is not opened '
                                          'at all. Default false -- matches sg2/sg2_smtm, which run both '
                                          'D405s (RGB+depth, 15Hz). Set true if receiving from a sender '
                                          'that has the left D405 disabled.'),
        DeclareLaunchArgument('side_focus', default_value='false',
                              description='Show only the left/right D405s, magnified, in one row: '
                                          'left depth | left RGB | right RGB | right depth (head '
                                          'feed hidden). Press f in the window to toggle.'),
        DeclareLaunchArgument('side_focus_max_width', default_value='1900',
                              description='side_focus row is scaled to fit this width (px)'),
        DeclareLaunchArgument('side_focus_max_height', default_value='1000',
                              description='side_focus row is scaled to fit this height (px)'),
        # Unified receiver: auto-opens the known ports and displays whatever streams are present.
        Node(
            package='ffw_stream',
            executable='realsense_udp_receiver',
            name='unified_dashboard_receiver',
            namespace='cameras',
            parameters=[{
                'headless': LaunchConfiguration('headless'),
                'rgb_source': LaunchConfiguration('rgb_source'),
                'oakd_codec': LaunchConfiguration('oakd_codec'),
                'rs_codec': LaunchConfiguration('rs_codec'),
                'depth_codec': LaunchConfiguration('depth_codec'),
                'd435_codec': LaunchConfiguration('d435_codec'),
                'oakd_720p_video_port': LaunchConfiguration('oakd_720p_video_port'),
                'dual_rgb_no_depth': LaunchConfiguration('dual_rgb_no_depth'),
                'disable_left_d405': LaunchConfiguration('disable_left_d405'),
                'side_focus': ParameterValue(LaunchConfiguration('side_focus'), value_type=bool),
                'side_focus_max_width': ParameterValue(LaunchConfiguration('side_focus_max_width'), value_type=int),
                'side_focus_max_height': ParameterValue(LaunchConfiguration('side_focus_max_height'), value_type=int),
            }],
            output='screen'
        )
    ])
