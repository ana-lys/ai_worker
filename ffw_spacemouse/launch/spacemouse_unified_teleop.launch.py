import glob
import os
import re
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, EmitEvent, ExecuteProcess
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_prefix, get_package_share_directory


SPACEMOUSE_VENDOR = '256f'
SPACEMOUSE_PRODUCT = 'c63a'
LOGITECH_VENDOR = '046d'
LOGITECH_PRODUCT = 'c215'
LOGITECH_NAME = 'Extreme 3D'


def _scan_joysticks():
    """Classify every /dev/input/js* by USB vendor/product.

    Returns a dict {js_path: kind} for recognized devices ('spacemouse' or
    'logitech'). SpaceMice are 3Dconnexion 256f:c63a; the Logitech Extreme 3D
    Pro is 046d:c215.

    udevadm uses camelCase keys (ATTRS{idVendor}), NOT the slash form
    (ATTRS{id/vendor}) — the slash form never matched anything, so a missing
    Logitech silently defaulted to device 0 and stole a SpaceMouse. Detection
    is a single scan so the two never collide even when one is unplugged.
    """
    kinds = {}
    for js in sorted(glob.glob('/dev/input/js*')):
        try:
            out = subprocess.check_output(
                ['udevadm', 'info', '-a', '-n', js],
                text=True, stderr=subprocess.DEVNULL)
        except Exception:
            continue
        if (f'ATTRS{{idVendor}}=="{SPACEMOUSE_VENDOR}"' in out and
            f'ATTRS{{idProduct}}=="{SPACEMOUSE_PRODUCT}"' in out):
            kinds[js] = 'spacemouse'
        elif (f'ATTRS{{idVendor}}=="{LOGITECH_VENDOR}"' in out and
              f'ATTRS{{idProduct}}=="{LOGITECH_PRODUCT}"' in out and
              any('ATTRS{name}==' in line and LOGITECH_NAME.lower() in line.lower()
                  for line in out.splitlines())):
            kinds[js] = 'logitech'
    return kinds


def _sdl_index_map():
    """Map {/dev/input/jsN: SDL index} for every joystick.

    Jazzy's joy_node passes device_id straight to SDL_JoystickOpen(int), which
    wants the CONTIGUOUS SDL index (0..N-1), NOT the /dev/input/jsN suffix —
    js2 can be SDL index 1, so passing device_id=2 fails and that joystick
    never opens (the right SpaceMouse bug). We query SDL for each joystick's
    event-node path and bridge eventN -> jsN through the by-path symlink pairs
    that share a physical port (usb-0:1.4.1-event-joystick <-> usb-0:1.4.1-joystick).
    """
    sdl_map = {}
    try:
        import ctypes
        import ctypes.util
        sdl = ctypes.CDLL(ctypes.util.find_library('SDL2') or 'libSDL2-2.0.so.0')
        sdl.SDL_Init(0x00000200)  # SDL_INIT_JOYSTICK
        sdl.SDL_NumJoysticks.restype = ctypes.c_int
        sdl.SDL_JoystickPathForIndex.restype = ctypes.c_char_p
        n = sdl.SDL_NumJoysticks()

        # Build port -> event node / js node from the by-path symlinks,
        # preferring the plain usb- variant over the usbv2- one.
        port_to_event, port_to_js = {}, {}
        for link in sorted(glob.glob('/dev/input/by-path/*-joystick')):
            if '-usbv2-' in link:
                continue
            base = os.path.basename(link)
            if base.endswith('-event-joystick'):
                port_to_event[base[: -len('-event-joystick')]] = os.path.realpath(link)
            elif base.endswith('-joystick'):
                port_to_js[base[: -len('-joystick')]] = os.path.realpath(link)

        # SDL index -> event node -> js node
        event_to_js = {e: j for p, e in port_to_event.items()
                       for j in (port_to_js.get(p),) if j}
        for i in range(n):
            event = (sdl.SDL_JoystickPathForIndex(i) or b'').decode()
            js = event_to_js.get(event)
            if js:
                sdl_map[js] = i
        sdl.SDL_Quit()
    except Exception as exc:
        print(f'[spacemouse_unified_teleop] SDL index map unavailable '
              f'({exc}); falling back to contiguous js* order.')
    if not sdl_map:
        # Degraded fallback: assume SDL enumerates in jsN order.
        sdl_map = {js: i for i, js in enumerate(sorted(glob.glob('/dev/input/js*')))}
    return sdl_map


def _sdl_index(path):
    """jsN suffix (str) for a /dev/input/jsN path — NOT the SDL index.

    Kept only as a last-resort fallback when the SDL map is unavailable.
    """
    m = re.search(r'js(\d+)$', path)
    return m.group(1) if m else '0'


def _detect_spacemice(kinds, sdl_map):
    """Return the two SpaceMouse SDL indices as (left, right).

    Picks the classified SpaceMice, then sorts by physical USB path so the
    assignment is deterministic regardless of device-discovery order. Returns
    the CONTIGUOUS SDL index each device maps to — joy_node's device_id is an
    SDL_JoystickOpen index, not the jsN suffix (js2 can be SDL index 1).

    Returns (left_sdl_id, right_sdl_id) as strings, or (None, None) if fewer
    than 2 SpaceMice are found.
    """
    spacemice = sorted((js for js, k in kinds.items() if k == 'spacemouse'),
                       key=lambda p: int(_sdl_index(p)))

    if len(spacemice) < 2:
        print(f'[spacemouse_unified_teleop] WARNING: Expected 2 SpaceMice, '
              f'found {len(spacemice)}. Falling back to device_id 0 and 1.')
        return None, None

    # Resolve physical USB path for deterministic left/right assignment.
    # setdefault on a sorted glob keeps the plain usb- variant over usbv2-
    # (same physical port, either would do — just stay consistent).
    js_to_usbpath = {}
    for symlink in sorted(glob.glob('/dev/input/by-path/*-joystick')):
        if '-event-' in symlink:
            continue
        try:
            real = os.path.realpath(symlink)
            if real in spacemice:
                js_to_usbpath.setdefault(real, symlink)
        except Exception:
            continue

    if len(js_to_usbpath) >= 2:
        # Sort by USB path string for deterministic assignment
        sorted_usb = sorted(js_to_usbpath.items(), key=lambda x: x[1])
        left_js = sorted_usb[0][0]
        right_js = sorted_usb[1][0]
    else:
        # Fall back to js* numeric order
        left_js = spacemice[0]
        right_js = spacemice[1]
        print(f'[spacemouse_unified_teleop] WARNING: Could not resolve USB '
              f'paths; falling back to js* order for left/right assignment.')

    # SDL indices (contiguous) via the SDL map; jsN only as last resort.
    left_id = str(sdl_map.get(left_js, _sdl_index(left_js)))
    right_id = str(sdl_map.get(right_js, _sdl_index(right_js)))

    left_usb = js_to_usbpath.get(left_js, left_js)
    right_usb = js_to_usbpath.get(right_js, right_js)

    print(f'[spacemouse_unified_teleop] Auto-detected SpaceMice:')
    print(f'  LEFT  arm ← SDL {left_id}  ({left_usb})')
    print(f'  RIGHT arm ← SDL {right_id} ({right_usb})')

    return left_id, right_id


def _detect_logitech(kinds, sdl_map):
    """Return the SDL index (str) of the Logitech Extreme 3D, or None."""
    for js, k in kinds.items():
        if k == 'logitech':
            return str(sdl_map.get(js, _sdl_index(js)))
    return None


def launch_setup(context):
    ffw_spacemouse_dir = get_package_share_directory('ffw_spacemouse')
    mapper_launch_file = os.path.join(ffw_spacemouse_dir, 'launch', 'spacemouse_mapper.launch.py')  # file name unchanged (launch file rename would break external refs)

    hardware_mode_str = LaunchConfiguration('hardware_mode').perform(context)
    hardware_mode = hardware_mode_str.lower() in ('true', '1', 'yes')
    robot_model = LaunchConfiguration('robot_model').perform(context)

    # One scan up front classifies every joystick (SpaceMouse vs Logitech) by
    # USB vendor/product, so the two are never confused even when one is
    # unplugged — a missing Logitech must not steal a SpaceMouse's device slot.
    kinds = _scan_joysticks()
    # Map every joystick to its contiguous SDL index — joy_node's device_id
    # is an SDL_JoystickOpen index, not the jsN suffix.
    sdl_map = _sdl_index_map()

    # Resolve device IDs — auto-detect if left at defaults
    left_id = LaunchConfiguration('left_device_id').perform(context)
    right_id = LaunchConfiguration('right_device_id').perform(context)

    # Logitech joystick override. Resolve its real SDL index; if none is
    # connected we skip the logitech node entirely (never launch against
    # device 0, which would be a SpaceMouse).
    use_logitech_str = LaunchConfiguration('use_logitech').perform(context)
    use_logitech = use_logitech_str.lower() in ('true', '1', 'yes')
    logitech_device_id = LaunchConfiguration('logitech_device_id').perform(context)
    logitech_id = None
    if use_logitech:
        if logitech_device_id != '-1':
            logitech_id = logitech_device_id
        else:
            logitech_id = _detect_logitech(kinds, sdl_map)
            if logitech_id is None:
                print('[spacemouse_unified_teleop] WARNING: use_logitech:=true '
                      'but no Logitech Extreme 3D Pro detected — skipping '
                      'logitech teleop rather than grabbing a SpaceMouse.')

    # Quest controller ARM override
    use_quest_str = LaunchConfiguration('use_quest').perform(context)
    use_quest = use_quest_str.lower() in ('true', '1', 'yes')
    quest_device = LaunchConfiguration('quest_device').perform(context)

    # teleop_core (MARKER_TELEOP_PLAN phase 0): the only publisher of arm goals
    # and /cmd_vel; joy_base / Logitech / mappers feed it. teleop_frame
    # marker_frame anchors the EE goals on the board (joy_hand_marker) and
    # turns on the marker health gate + base clamp; it implies teleop_core.
    teleop_frame = LaunchConfiguration('teleop_frame').perform(context)
    if teleop_frame not in ('base_link', 'marker_frame'):
        raise RuntimeError(f"teleop_frame must be base_link or marker_frame, got '{teleop_frame}'")
    use_teleop_core = (teleop_frame == 'marker_frame' or
                       LaunchConfiguration('use_teleop_core').perform(context).lower() in ('true', '1', 'yes'))
    core_str = 'true' if use_teleop_core else 'false'

    if left_id == '0' and right_id == '1':
        auto_left, auto_right = _detect_spacemice(kinds, sdl_map)
        if auto_left is not None:
            left_id = auto_left
            right_id = auto_right

    nodes = []

    # Left SpaceMouse Mapper (includes joy_node)
    nodes.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mapper_launch_file),
            launch_arguments={
                'target_arm': 'left',
                'device_id': left_id,
                'use_teleop_core': core_str,
                'teleop_frame': teleop_frame,
                'left_ctrl_override_enabled': LaunchConfiguration('left_ctrl_override_enabled'),
                'block_sideways': LaunchConfiguration('block_sideways'),
            }.items()
        )
    )

    # Right SpaceMouse Mapper (includes joy_node)
    nodes.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mapper_launch_file),
            launch_arguments={
                'target_arm': 'right',
                'device_id': right_id,
                'use_teleop_core': core_str,
                'teleop_frame': teleop_frame,
                'left_ctrl_override_enabled': LaunchConfiguration('left_ctrl_override_enabled'),
                'block_sideways': LaunchConfiguration('block_sideways'),
            }.items()
        )
    )

    # Base Teleop Node
    base_teleop_node = Node(
        package='ffw_spacemouse',
        executable='joy_base',
        name='joy_base',
        output='screen',
        parameters=[{
            'base_joy_topic': '/right/joy',
            'aux_joy_topic':  '/left/joy',
            'head_topic': '/leader/joystick_controller_left/joint_trajectory',
            'max_linear_vel': 0.6,
            'max_angular_vel': 0.5,
            'head_step': 0.03125,
            'axis_x': 1,
            'axis_y': 0,
            'axis_yaw': 5,
            'axis_z': 2,
            'axis_pitch': 3,
            'axis_head_pan': 5,
            'invert_x': False,
            'invert_y': False,
            'invert_yaw': False,
            'invert_z': False,
            'invert_pitch': False,
            'invert_head_pan': False,
            'hardware_mode': hardware_mode,
            'use_teleop_core': use_teleop_core,
        }]
    )
    nodes.append(base_teleop_node)

    if use_teleop_core:
        nodes.append(
            Node(
                package='ffw_spacemouse',
                executable='teleop_core',
                name='teleop_core',
                output='screen',
                parameters=[{
                    'marker_health': teleop_frame == 'marker_frame',
                    'head_topic': '/leader/joystick_controller_left/joint_trajectory',
                }]
            )
        )

    # IK Solver Teleop Node
    quest_debug_solver_str = LaunchConfiguration('quest_debug_solver').perform(context)
    quest_debug_solver = quest_debug_solver_str.lower() in ('true', '1', 'yes')
    goal_source = LaunchConfiguration('goal_source').perform(context)
    no_finger = LaunchConfiguration('no_finger').perform(context).lower() in ('true', '1', 'yes')
    collision_scale = float(LaunchConfiguration('collision_scale').perform(context))
    lock_lift = LaunchConfiguration('lock_lift').perform(context).lower() in ('true', '1', 'yes')
    right_wall = LaunchConfiguration('right_wall').perform(context).lower() in ('true', '1', 'yes')
    if right_wall and no_finger:
        raise RuntimeError('right_wall:=true has no no_finger variant; drop no_finger.')
    # right_wall / no_finger only exist as bg2 variants, so they override
    # robot_model; otherwise robot_model picks the scene (smtm = SG2 SMTM).
    if right_wall:
        ik_scene = 'scene_inverse_kinematic_right_wall.xml'
    elif no_finger:
        ik_scene = 'scene_inverse_kinematic_no_finger.xml'
    elif robot_model == 'smtm':
        ik_scene = 'scene_inverse_kinematic_smtm.xml'
    elif robot_model == 'bg2':
        ik_scene = 'scene_inverse_kinematic.xml'
    else:
        raise RuntimeError(f"robot_model must be smtm or bg2, got '{robot_model}'")
    ik_scene_override = LaunchConfiguration('ik_scene').perform(context).strip()
    if ik_scene_override:
        if right_wall or no_finger:
            raise RuntimeError('ik_scene:= cannot be combined with right_wall/no_finger.')
        ik_scene = ik_scene_override
    print(f'[spacemouse_unified_teleop] IK scene: {ik_scene}')
    ik_solver_node = Node(
        package='ffw_collision_checker',
        executable='ffw_ik_solver_teleop',
        name='ffw_ik_solver_teleop',
        output='screen',
        parameters=[{
                'hardware_mode': hardware_mode,
                'robot_model': robot_model,
                'quest_debug_solver': quest_debug_solver,
                'goal_source': goal_source,
                'ik_scene': ik_scene,
                'collision_scale': collision_scale,
                # teleop_core applies the BASE-mode lift itself (D7)
                'joy_lift': not use_teleop_core,
                # Lift locked for arm teleop by default (otherwise the IK uses it as the cheap way down and drives
                # it to its limit); ik_solver_cli.py can still toggle it free. lock_lift:=false starts it free.
                'hard_locked_joints': ['lift_joint'] if lock_lift else [''],
                # auto-unstick + micro-response tuning (all off by default = today's behaviour)
                'unstick_enabled': LaunchConfiguration('unstick').perform(context).lower() in ('true', '1', 'yes'),
                'ik_tolerance': float(LaunchConfiguration('ik_tolerance').perform(context)),
                'fine_step': float(LaunchConfiguration('fine_step').perform(context)),
                'accel_limit': float(LaunchConfiguration('accel_limit').perform(context)),
                'unstick_max_vel': float(LaunchConfiguration('unstick_max_vel').perform(context)),
                'unstick_max_acc': float(LaunchConfiguration('unstick_max_acc').perform(context)),
                'unstick_line_speed': float(LaunchConfiguration('unstick_line_speed').perform(context)),
                'smtm_parts_topic': LaunchConfiguration('smtm_parts_topic').perform(context),
                'smtm_parts_shm': LaunchConfiguration('smtm_parts_shm').perform(context),
                'smtm_parts_frame': LaunchConfiguration('smtm_parts_frame').perform(context),
                'smtm_sim': LaunchConfiguration('smtm_sim').perform(context).lower() in ('true', '1', 'yes'),
                'wait_for_stable_joint_states':
                    LaunchConfiguration('wait_for_stable_joint_states').perform(context).lower() in ('true', '1', 'yes'),
                'smtm_view_config': LaunchConfiguration('smtm_view_config').perform(context),
            }]
    )
    nodes.append(ik_solver_node)

    # ZMQ HIL gateway (external controller <-> robot link). Binds the two
    # observation rails: Obs (EE poses + grippers + relayed /joint_states)
    # on 6001 and Priv (head-camera tf + per-tick commanded EEDelta) on 6003,
    # the control SUB on 6002, and Record (left A/X + B/Y button event) on
    # 6004 -- forwards ControlCmd goals to /quest/<arm>/ee_target_pose +
    # /quest/<arm>/trigger (same channels the spacemouse quest path uses).
    # priv_port/record_port aren't overridden here, so they use protocol
    # defaults (6003/6004), matching the standalone
    # `ros2 run ffw_zmqinterface gateway_node` invocation.
    nodes.append(
        Node(
            package='ffw_zmqinterface',
            executable='gateway_node',
            name='zmq_spacemouse_gateway',
            output='screen',
            parameters=[{
                'state_port': 6001,
                'control_port': 6002,
                'hz': 100.0,
            }]
        )
    )

    # Logitech Joystick (optional — base control override). Only launched when
    # a real Logitech was detected (or an explicit device id was given), so it
    # never opens a SpaceMouse by mistake.
    if use_logitech and logitech_id is not None:
        logitech_launch = os.path.join(
            ffw_spacemouse_dir, 'launch', 'logitech_teleop.launch.py')
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(logitech_launch),
                launch_arguments={
                    'device_id': logitech_id,
                    'max_linear_vel': '0.6',
                    'max_angular_vel': '0.5',
                    'head_step': '0.05',
                    'elevation_goal_a': '-0.1',
                    'elevation_goal_b': '0.15',
                    'use_teleop_core': core_str,
                }.items()
            )
        )

    # Quest controller bridge (optional — ARM override). quest_to_ros2.py is the
    # pure telemetry bridge publishing /quest_state (no control logic). Its
    # output goes to the launch log, not the console, so the mapper/base node
    # prints stay readable instead of being flooded by the bridge's 100 Hz HUD
    # (quest_teleop_plan §7). For a live quest HUD, run the script with --tui
    # in its own terminal.
    if use_quest:
        quest_script = os.path.join(
            get_package_prefix('ffw_spacemouse'),
            'lib', 'ffw_spacemouse', 'quest_to_ros2.py')
        nodes.append(
            ExecuteProcess(
                cmd=['python3', quest_script, '--port', quest_device],
                output='log',
            )
        )

    # Shut down the whole launch cleanly when the IK viewer window is closed
    nodes.append(
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=ik_solver_node,
                on_exit=[
                    EmitEvent(event=Shutdown(reason='IK viewer window closed'))
                ]
            )
        )
    )

    # Failsafe shutdown event — registered against the base_teleop_node
    if hardware_mode:
        nodes.append(
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=base_teleop_node,
                    on_exit=[
                        EmitEvent(event=Shutdown(
                            reason='SpaceMouse Base Teleop terminated due to Joint State Failsafe!'))
                    ]
                )
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware_mode', default_value='true',
            description='If true, enables base teleop, mode switching, and hardware/Gazebo sync.'),
        DeclareLaunchArgument(
            'robot_model', default_value='smtm',
            description='IK model: smtm (SG2 SMTM, scene_inverse_kinematic_smtm.xml, default) or '
                        'bg2 (RH-P12-RN-A grippers, scene_inverse_kinematic.xml).'),
        DeclareLaunchArgument(
            'use_teleop_core', default_value='false',
            description='Route arm goals, /cmd_vel, lift and head through teleop_core '
                        '(SpaceMouse-first merge with the Logitech, no 2 s take-over). '
                        'Off until validated on the robot.'),
        DeclareLaunchArgument(
            'teleop_frame', default_value='base_link',
            description='EE goal frame: base_link, or marker_frame (goals anchored on the '
                        'AprilTag board; implies use_teleop_core, marker health gate + base '
                        'clamp; see marker_frame_teleop.launch.py).'),
        DeclareLaunchArgument('unstick', default_value='false',
            description='Auto-unstick on both arms (stall >= 1 s at full push -> background detour/tilt search, '
                        'plays at 2 s while you hold the push; let go = cancel).'),
        DeclareLaunchArgument('ik_tolerance', default_value='-1',
            description='IK convergence tolerance in m (-1 = static 2.5e-3). Sim-tested: 0.0001.'),
        DeclareLaunchArgument('fine_step', default_value='0',
            description='Continuous fine step near the target (0 = off). Sim-tested: 0.8 (fine_radius 5 mm).'),
        DeclareLaunchArgument('unstick_max_vel', default_value='2.0',
            description='Auto-unstick plan timing: joint speed limit (rad/s)'),
        DeclareLaunchArgument('unstick_max_acc', default_value='6.0',
            description='Auto-unstick plan timing: joint acceleration limit (rad/s^2)'),
        DeclareLaunchArgument('unstick_line_speed', default_value='0.10',
            description='Auto-unstick plan timing: gripper speed along the push (m/s)'),
        DeclareLaunchArgument('smtm_parts_topic', default_value='off',
                              description='SMTM connector mode: live detected parts + measured jaw from '
                                          '<topic>/<part>/pose, <topic>/gripper_r/jaw (e.g. /detection/live; off = normal)'),
        DeclareLaunchArgument('smtm_parts_shm', default_value='off',
                              description='SMTM connector mode: detector result in /dev/shm/<name>_out, same PC '
                                          '(e.g. smmt_live_cam0; off = not used)'),
        DeclareLaunchArgument('smtm_parts_frame', default_value='cam',
                              description='cam = part poses in the wrist camera frame, placed with the model camera FK; '
                                          'mujoco = the detector world poses'),
        DeclareLaunchArgument('smtm_sim', default_value='false',
                              description='Simulated SMTM connector rack instead of the detector: 6 females in a row '
                                          'in front of the robot + the male clamped in the right gripper (display only; '
                                          'for camera tuning and aiming tests in simulation)'),
        DeclareLaunchArgument('smtm_view_config', default_value='',
                              description='JSON with the bottom split-view cameras (relative to the selected female), '
                                          'written by the viewer "Save views" button. Empty = '
                                          '~/.config/ffw/smtm_split_cams.json when it exists, else the model cameras'),
        DeclareLaunchArgument('wait_for_stable_joint_states', default_value='true',
                              description='Startup: wait for a steady /joint_states stream (>=95 Hz over 1 s) before '
                                          'snapping the model to the robot. false = sync on the first joint state '
                                          '(fake robot / simulation: saves ~2 s; smtm_sim.sh sets it)'),
        DeclareLaunchArgument('accel_limit', default_value='0',
            description='Uniform joint acceleration cap, rad/s^2 (0 = off). Sim-tested: 15.'),
        DeclareLaunchArgument('block_sideways', default_value='false',
            description='Mapper wind-up guard clamps only along the push: a blocked arm stops instead of sliding.'),
        DeclareLaunchArgument(
            'lock_lift', default_value='true',
            description='Start ffw_ik_solver_teleop with lift_joint locked (hard_locked_joints); '
                        'toggle it free with ik_solver_cli.py.'),
        DeclareLaunchArgument(
            'collision_scale', default_value='0.5',
            description='IK solver collision safety-distance scale, clamped to [0.2, 1.0]: every '
                        'd_safe (global 10 cm, left/right grippers 1 cm) x this. Live: '
                        'ros2 param set /ffw_ik_solver_teleop collision_scale 0.5'),
        DeclareLaunchArgument(
            'no_finger', default_value='false',
            description='IK solver + its viewer use the model without the 8 RH-P12-RN-A finger '
                        'bodies (scene_inverse_kinematic_no_finger.xml); every margin unchanged.'),
        DeclareLaunchArgument(
            'right_wall', default_value='false',
            description='IK solver uses scene_inverse_kinematic_right_wall.xml: a static '
                        'wall at y = -0.55 m the arms are kept d_safe off, with a virtual '
                        'wall-force arrow in the viewer (param wall_force_k, N/m).'),
        DeclareLaunchArgument(
            'ik_scene', default_value='',
            description='Explicit IK scene file in ffw_collision_checker/3rd_party/robotis_ffw, e.g. '
                        'scene_inverse_kinematic_right_wall.xml. Empty = pick from '
                        'right_wall/no_finger/robot_model (default smtm scene).'),
        DeclareLaunchArgument(
            'goal_source', default_value='ee',
            description="IK solver teleop goal source: 'ee' (spacemouse/quest, default) or 'rail' "
                        "(external controller streams qpos on /qpos_rail). Runtime-flippable via "
                        "`ros2 param set` or the /teleop_goal_source topic."),
        DeclareLaunchArgument(
            'left_device_id', default_value='0',
            description='SDL joystick index for left SpaceMouse (auto-detected if left at default).'),
        DeclareLaunchArgument(
            'right_device_id', default_value='1',
            description='SDL joystick index for right SpaceMouse (auto-detected if left at default).'),
        DeclareLaunchArgument(
            'use_logitech', default_value='false',
            description='Enable Logitech Extreme 3D Pro as base control override.'),
        DeclareLaunchArgument(
            'logitech_device_id', default_value='-1',
            description='SDL device index for Logitech (auto-detect if -1).'),
        DeclareLaunchArgument(
            'use_quest', default_value='true',
            description='Enable Quest controller ARM override (runs the quest_to_ros2.py bridge). Defaults on so the unified launch is the one entry point -- pass use_quest:=false to fall back to spacemouse-only.'),
        DeclareLaunchArgument(
            'quest_device', default_value='9500',
            description='Port the Quest stream arrives on (passed to quest_to_ros2.py --port).'),
        DeclareLaunchArgument(
            'quest_debug_solver', default_value='false',
            description='Forward to ffw_ik_solver_teleop: print the pre-clip target vs achieved pose + solveStep result for quest slow->fast diagnostics.'),
        DeclareLaunchArgument(
            'left_ctrl_override_enabled', default_value='false',
            description='Forward to joy_hand (right arm only): enable the left-controller '
                        'continuous override -- trigger scales SpaceMouse speed, grip re-levels '
                        'roll/yaw to zero. Independent of the 2-handed trigger+grip engage/track '
                        'gesture, which always stays active regardless of this flag. Default off.'),
        OpaqueFunction(function=launch_setup),
    ])
