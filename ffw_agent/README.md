# ffw_agent — client PC setup for the FFW robot

Every PC that talks ROS to the robot over the room LAN needs this.

## Network layout

```
PC (room LAN 192.168.0.x, wired) ──> robot router WAN 192.168.0.157 (DMZ) ──> robot Jetson eth0 192.168.6.2
```

- The robot sits behind its own router. Router WAN = `192.168.0.157`, DMZ forwards everything to the robot `192.168.6.2`.
- Camera streams (UDP) already go robot → router → PC directly.
- **ROS / DDS used to go over tailscale.** The robot's nodes only advertise `192.168.6.2` and
  their tailscale address. A PC can't reach `192.168.6.2` without a route, so every teleop command, every
  acknowledgement and a duplicate copy of every robot topic went through tailscale.

Measured 2026-12-11, `/joint_states` robot → PC:

| path | latency p50 | p99 |
|---|---|---|
| tailscale, during teleop | 8.5 ms | ~22 ms |
| LAN via router (this setup), 100 Hz test publisher | 0.74 ms | 0.9 ms |
| PC → robot (teleop direction), LAN | 0.87 ms | ~1 ms |

The robot itself publishes `/joint_states` 1.6–1.9 ms after the stamp, idle or teleoperating.
The motor bus is not the bottleneck.

## Setup on each PC (one time)

1. **Route to the robot network** through the robot router. This is persistent; use your wired
   connection's name from `nmcli con show`:
   ```bash
   sudo nmcli connection modify "Wired connection 1" +ipv4.routes "192.168.6.0/24 192.168.0.157"
   sudo ip route add 192.168.6.0/24 via 192.168.0.157   # apply now without reconnecting
   ping -c 3 192.168.6.2                                 # ~1 ms, ttl 63
   ```
   (`/24` = all of 192.168.6.0–255, i.e. everything behind the robot router.)

2. **Fast DDS profile.** Add to `~/.bashrc`:
   ```bash
   export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/robotis_ws/src/ai_worker/ffw_agent/config/fastdds_pc_lan.xml
   ```
   The profile allows only the wired card **`eno1`** plus loopback. If this PC's wired card has a
   different name (`ip -br link`), copy the file and change `<interface name="eno1"/>`.

3. Open new terminals, or `source ~/.bashrc`, and **restart every ROS process that was already running**.
   A process started without the profile still sees PC-local nodes but not the robot.

Check: `ros2 topic list` shows robot topics, and `tailscale status` shows no ROS-rate traffic to `ffw-snpr48a1017`.

## Robot side

`ffw_bringup/config/ffw_sg2_smtm/fastdds_robot_lan.xml` allows only `eth0` + loopback (no tailscale0 / docker0).
`ffw_sg2_smtm_follower_ai_stream.launch.py` sets it automatically. `lan_dds:=false` goes back to Fast DDS defaults.

The robot profile contains **no PC address**. Each PC contacts `192.168.6.2` (its profile lists it as a peer),
and the robot answers whoever announced itself. Any number of PCs work, PCs can change IP, and the robot
finds them again after a restart. PCs find each other with normal multicast on the room LAN.

## Multiple PCs

- Each PC: steps 1–3 above.
- **Only one PC may command the robot** (IK solver / teleop mapper / trajectory senders). Two command sources
  fight over the same controllers.
- Watching or recording from another PC is fine. See the notes below on subscribing.

## Things that still slow `/joint_states`

- **Every new subscriber/participant** (`ros2 topic hz/echo`, starting a bag, launching a node) stalls the robot's
  publisher for ~2 s: 80–86 Hz idle, down to ~57 Hz during teleop. Don't start them mid-teleop.
- **Pulling heavy robot topics to the PC** (`/dynamic_joint_states`, `/tf`, `/diagnostics`, all-topic bags,
  param dumps) adds latency. `ffw_stream/scripts/record_session.sh` keeps them out unless `EXTRA_ROBOT_TOPICS=1`.

## Rollback

- PC: remove the `FASTRTPS_DEFAULT_PROFILES_FILE` line, then
  `sudo nmcli connection modify "Wired connection 1" -ipv4.routes "192.168.6.0/24 192.168.0.157"`.
- Robot: launch with `lan_dds:=false`.
- Both sides must agree. A PC with the profile can't reach a robot without it over tailscale, and vice versa.
