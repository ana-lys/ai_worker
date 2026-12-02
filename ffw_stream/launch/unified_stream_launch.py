import glob
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

# Head camera auto-detect (rgb_source:=auto): first match by USB vendor[:product]
# in /sys/bus/usb/devices wins. Every pick streams 1280x720 at the launch fps.
_HEAD_CAMERAS = (
    # (label, rgb_source, vendor, products or None = any)
    ('OAK-D', 'oakd_lite_720p', '03e7', None),           # Movidius (booted f63b / boot 2485)
    ('D435', 'd435', '8086', {'0b07', '0b3a'}),          # D435 / D435i (D405 is 0b5b)
    ('ZED', 'zedm', '2b03', None),                       # Stereolabs
)


def _detect_head_camera():
    present = set()
    for dev in glob.glob('/sys/bus/usb/devices/*'):
        try:
            with open(os.path.join(dev, 'idVendor')) as f:
                vendor = f.read().strip().lower()
            with open(os.path.join(dev, 'idProduct')) as f:
                product = f.read().strip().lower()
        except OSError:
            continue
        present.add((vendor, product))
    for label, source, vendor, products in _HEAD_CAMERAS:
        if any(v == vendor and (products is None or p in products) for v, p in present):
            return label, source
    return None, None


def generate_launch_description():
    dest_ip_arg = DeclareLaunchArgument('dest_ip', default_value='192.168.0.241')
    base_port_arg = DeclareLaunchArgument('base_port', default_value='9000')
    fps_arg = DeclareLaunchArgument('fps', default_value='15')
    d405_width_arg = DeclareLaunchArgument(
        'd405_width', default_value='640',
        description='D405 depth + colour width. 640x480 default (4:3, ~78x63 deg FOV vs 480x270 ~89x58 deg). '
                    'Depth and colour must share one size; 640x360 has no USB2 colour mode at 15 Hz')
    d405_height_arg = DeclareLaunchArgument(
        'd405_height', default_value='480',
        description='D405 depth + colour height (480x270 = previous default)')
    enable_d405s_arg = DeclareLaunchArgument(
        'enable_d405s',
        default_value='true',
        description='Enable the D405 hand cameras'
    )
    dual_rgb_no_depth_arg = DeclareLaunchArgument(
        'dual_rgb_no_depth',
        default_value='false',
        description='Set true to disable depth capture/transmission on both D405s '
                    '(both cameras are always RGB regardless of this flag).'
    )
    disable_left_d405_arg = DeclareLaunchArgument(
        'disable_left_d405',
        default_value='false',
        description='Do not open the left D405 at all (neither IR nor depth); '
                    'the right D405 and OAK-D head are unaffected.'
    )
    rgb_source_arg = DeclareLaunchArgument(
        'rgb_source',
        default_value='auto',
        description='Head camera: auto (default; USB-detect OAK-D > D435 > ZED, 720p at fps), '
                    'or force oakd_lite_720p_hw, d435, zedm, oakd_lite, oakd_lite_720p, oakd_lite_720p_mjpeg, none'
    )
    d435_codec_arg = DeclareLaunchArgument(
        'd435_codec',
        default_value='mjpeg',
        description='D435 head stream codec: mjpeg (default, jpegenc q90 like the OAK-D MJPEG feed; '
                    'a lost packet costs one frame) or h264'
    )
    d405_codec_arg = DeclareLaunchArgument(
        'd405_codec',
        default_value='mjpeg',
        description='D405 RGB + depth codec: mjpeg (default, jpegenc q90, intra-only) or h264 '
                    '(x264 2 Mbps). rgb_source:=oakd_lite_720p_mjpeg forces mjpeg. '
                    'Receiver rs_codec must match.'
    )
    depth_codec_arg = DeclareLaunchArgument(
        'depth_codec',
        default_value='zstd',
        description='D405 depth: zstd (default, lossless 16-bit Z16, delta filter + zstd-1 over UDP, ~10 Mbps/camera), '
                    'raw (uncompressed Z16, ~31 Mbps/camera -- too much for a 100 Mbps link with both), '
                    'or mjpeg8 (legacy 8-bit curve via d405_codec). Receiver depth_codec must match.'
    )
    d435_apriltag_hz_arg = DeclareLaunchArgument(
        'd435_apriltag_hz',
        default_value='15',
        description='D435 AprilTag board-detection passes per second (15 = every frame at 15 fps)'
    )
    d435_calib_arg = DeclareLaunchArgument(
        'd435_calib',
        default_value=os.path.join(get_package_share_directory('ffw_stream'), 'config',
                                   'd435_head_calib_1280x720.yaml'),
        description='D435 head RGB intrinsics (OpenCV yaml) published on /d435/camera_info, '
                    '/head_camera/camera_info and used by the board detector; empty = factory calibration'
    )
    d435_bitrate_arg = DeclareLaunchArgument(
        'd435_bitrate_kbps',
        default_value='10000',
        description='D435 head stream x264 bitrate in kbps when d435_codec:=h264 (default 10000)'
    )
    use_h264_arg = DeclareLaunchArgument(
        'use_h264',
        default_value='true',
        description='OAK-D codec (fallback only): true=H264 Baseline (default), false=MJPEG'
    )
    oakd_video_port_arg = DeclareLaunchArgument(
        'oakd_video_port',
        default_value='9110',
        description='OAK-D 720p stream video port (fallback uses 9100)'
    )
    oakd_bitrate_arg = DeclareLaunchArgument(
        'oakd_bitrate_kbps',
        default_value='20000',
        description='OAK-D 720p host x264enc bitrate in kbps'
    )
    oakd_hw_bitrate_arg = DeclareLaunchArgument(
        'oakd_hw_bitrate_kbps',
        default_value='8000',
        description='OAK-D 720p on-device HW-encoder CBR bitrate in kbps (default 8000 = 8 Mbps)'
    )
    color_exposure_arg = DeclareLaunchArgument(
        'color_exposure',
        default_value='0',
        description='Fixed color exposure (us) for the D405 RGB stream; '
                    '0 = keep SDK default auto-exposure'
    )
    color_wb_arg = DeclareLaunchArgument(
        'color_wb',
        default_value='0',
        description='Fixed manual white balance (K) for the D405 RGB stream; '
                    '0 = leave SDK default white balance'
    )
    stream_to_server_arg = DeclareLaunchArgument(
        'stream_to_server',
        default_value='false',
        description='Retarget ALL camera streams to the AI server 192.168.0.249 '
                    'instead of dest_ip (default base station 192.168.0.241)'
    )

    def launch_setup(context, *args, **kwargs):
        dest_ip = LaunchConfiguration('dest_ip').perform(context)
        # stream_to_server=true retargets every stream from dest_ip (default:
        # base station 192.168.0.241) to the AI server 192.168.0.249.
        if LaunchConfiguration('stream_to_server').perform(context).lower() == 'true':
            dest_ip = '192.168.0.249'
        base_port = LaunchConfiguration('base_port').perform(context)
        fps = LaunchConfiguration('fps').perform(context)
        enable_d405s = LaunchConfiguration('enable_d405s').perform(context).lower() == 'true'
        dual_rgb_no_depth = LaunchConfiguration('dual_rgb_no_depth').perform(context).lower() == 'true'
        disable_left_d405 = LaunchConfiguration('disable_left_d405').perform(context).lower() == 'true'
        rgb_source = LaunchConfiguration('rgb_source').perform(context)
        if rgb_source == 'auto':
            label, detected = _detect_head_camera()
            if detected is None:
                print('[unified_stream] rgb_source=auto: no OAK-D / D435 / ZED on USB '
                      '-- streaming the D405s only')
                rgb_source = 'none'
            else:
                print(f'[unified_stream] rgb_source=auto: {label} detected '
                      f'-> {detected} (1280x720 @ {LaunchConfiguration("fps").perform(context)} Hz)')
                rgb_source = detected
        color_exposure = LaunchConfiguration('color_exposure').perform(context)
        color_wb = LaunchConfiguration('color_wb').perform(context)
        oakd_video_port = LaunchConfiguration('oakd_video_port').perform(context)
        oakd_bitrate = LaunchConfiguration('oakd_bitrate_kbps').perform(context)
        oakd_hw_bitrate = LaunchConfiguration('oakd_hw_bitrate_kbps').perform(context)
        actions = []

        # RealSense streamer can be used for D405s and/or D435 RGB.
        if enable_d405s or rgb_source == 'd435':
            rs_exec = os.path.join(get_package_prefix('ffw_stream'), 'lib', 'ffw_stream', 'realsense_udp_streamer')
            d405_flag = '--enable-d405s' if enable_d405s else '--disable-d405s'
            d435_flag = '--d435-rgb' if rgb_source == 'd435' else '--no-d435-rgb'
            # positional: dest_ip base_port width height fps (fps = the shared launch fps)
            cmd = [rs_exec, dest_ip, base_port,
                   LaunchConfiguration('d405_width').perform(context),
                   LaunchConfiguration('d405_height').perform(context),
                   fps, d405_flag, d435_flag,
                   '--d435-fps', fps,
                   '--d435-codec', LaunchConfiguration('d435_codec').perform(context),
                   '--d435-apriltag-hz', LaunchConfiguration('d435_apriltag_hz').perform(context),
                   '--d435-bitrate', LaunchConfiguration('d435_bitrate_kbps').perform(context)]
            d435_calib = LaunchConfiguration('d435_calib').perform(context)
            if d435_calib:
                cmd += ['--d435-calib', d435_calib]
            if dual_rgb_no_depth:
                cmd += ['--dual-rgb-no-depth']
            if disable_left_d405:
                cmd += ['--disable-left-d405']
            # D405 codec: d405_codec (default mjpeg); the all-MJPEG profile
            # forces mjpeg. Independent of the D435 (d435_codec) and OAK-D.
            d405_codec = LaunchConfiguration('d405_codec').perform(context)
            if rgb_source == 'oakd_lite_720p_mjpeg' or d405_codec != 'h264':
                cmd += ['--mjpeg']
            else:
                cmd += ['--h264']
            cmd += ['--depth-codec', LaunchConfiguration('depth_codec').perform(context)]
            if color_exposure != '0':
                cmd += ['--color-exposure', color_exposure]
            if color_wb != '0':
                cmd += ['--color-wb', color_wb]
            actions.append(
                ExecuteProcess(cmd=cmd, output='screen')
            )

        if rgb_source == 'zedm':
            zed_exec = os.path.join(get_package_prefix('ffw_stream'), 'lib', 'ffw_stream', 'zed_udp_streamer')
            actions.append(
                ExecuteProcess(
                    cmd=[
                        'bash', '-c',
                        'NVJPEG=$(find /usr/lib/aarch64-linux-gnu -name libnvjpeg.so | head -n 1); '
                        'if [ -z "$NVJPEG" ]; then NVJPEG=$(find /usr/lib/aarch64-linux-gnu/nvidia -name "libjpeg.so*" | head -n 1); fi; '
                        'if [ -z "$NVJPEG" ]; then NVJPEG=$(find /usr/lib/aarch64-linux-gnu/tegra -name "libjpeg.so*" | head -n 1); fi; '
                        'echo "[ZED] Preloading proprietary NVIDIA JPEG library: $NVJPEG"; '
                        'export LD_PRELOAD=$NVJPEG; "$0" "$1" "$2" "$3" "$4"',
                        zed_exec,
                        dest_ip,
                        base_port,
                        fps,
                        '720'
                    ],
                    output='screen'
                )
            )
        elif rgb_source == 'oakd_lite':
            # Fallback: OAK-D 1080p HW-encode (CBR 8 Mbps) via its own launch file
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(
                            get_package_share_directory('ffw_stream'),
                            'launch', 'oakd_stream_launch.py'
                        )
                    ),
                    launch_arguments={
                        'dest_ip': dest_ip,
                        'base_port': base_port,
                        'fps': fps,
                        'use_h264': LaunchConfiguration('use_h264'),
                    }.items()
                )
            )
        elif rgb_source == 'oakd_lite_720p':
            # New: OAK-D 720p raw -> host-CPU x264 (~20 Mbps) via its own launch file
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(
                            get_package_share_directory('ffw_stream'),
                            'launch', 'oakd_720p_stream_launch.py'
                        )
                    ),
                    launch_arguments={
                        'dest_ip': dest_ip,
                        'video_port': oakd_video_port,
                        'fps': fps,
                        'bitrate_kbps': oakd_bitrate,
                    }.items()
                )
            )
        elif rgb_source == 'oakd_lite_720p_hw':
            # New: OAK-D native 720p @ 30 fps on-device HW-encode (H264-Baseline
            # zero-lag, same profile as the 1080p fallback). Takes the global
            # fps arg like the other OAK-D profiles; on-device CBR bitrate comes
            # from oakd_hw_bitrate_kbps.
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(
                            get_package_share_directory('ffw_stream'),
                            'launch', 'oakd_720p_hw_stream_launch.py'
                        )
                    ),
                    launch_arguments={
                        'dest_ip': dest_ip,
                        'video_port': oakd_video_port,
                        'fps': fps,
                        'bitrate_kbps': oakd_hw_bitrate,
                        'codec': 'h264',
                    }.items()
                )
            )
        elif rgb_source == 'oakd_lite_720p_mjpeg':
            # New profile: all-MJPEG zero-latency — OAK-D 720p@30 on-device
            # HW-encode (MJPEG q90) over the same 9110 feed as oakd_lite_720p_hw.
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(
                            get_package_share_directory('ffw_stream'),
                            'launch', 'oakd_720p_hw_stream_launch.py'
                        )
                    ),
                    launch_arguments={
                        'dest_ip': dest_ip,
                        'video_port': oakd_video_port,
                        'fps': fps,
                        'codec': 'mjpeg',
                    }.items()
                )
            )
        elif rgb_source not in ('d435', 'none'):
            raise RuntimeError(
                f"Unsupported rgb_source '{rgb_source}'. "
                "Use auto, d435, zedm, oakd_lite, oakd_lite_720p, oakd_lite_720p_hw, "
                "oakd_lite_720p_mjpeg, or none."
            )

        return actions

    return LaunchDescription([
        dest_ip_arg,
        base_port_arg,
        fps_arg,
        d405_width_arg,
        d405_height_arg,
        enable_d405s_arg,
        dual_rgb_no_depth_arg,
        disable_left_d405_arg,
        rgb_source_arg,
        d435_codec_arg,
        d405_codec_arg,
        depth_codec_arg,
        d435_apriltag_hz_arg,
        d435_calib_arg,
        d435_bitrate_arg,
        use_h264_arg,
        oakd_video_port_arg,
        oakd_bitrate_arg,
        oakd_hw_bitrate_arg,
        color_exposure_arg,
        color_wb_arg,
        stream_to_server_arg,
        OpaqueFunction(function=launch_setup)
    ])
