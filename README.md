# Go2 SDK Workspace

ROS2 Humble workspace for the Unitree Go2 Pro. Connects to the robot over Ethernet via CycloneDDS, consumes native ROS2 topics directly, and provides SLAM, Nav2 navigation, teleoperation, and camera streaming.

Designed for **Jetson** (default) and **PC** deployment.

---

## Architecture

```
src/
├── go2_sdk/                  # Unitree message definitions
│   ├── unitree_go/           #   SportModeState, LowState, WirelessController, ...
│   ├── unitree_api/          #   Request, Response (sport API)
│   ├── setup.sh              #   Quick environment setup
│   └── LICENSE
├── go2_description/          # URDF, meshes, display launch
├── go2_controller/           # C++ bridge nodes + gstreamer + configs
├── go2_elrs/                 # CRSF UART receiver and ELRS velocity input
├── go2_navigation/           # Nav2/SLAM params + 12 maps
├── go2_bringup/              # Launch files
└── pointcloud2_aggregator/   # External submodule (lidar aggregation)
```

### Data Flow

```
Go2 Robot (192.168.123.161) ──── Ethernet/CycloneDDS ──── Jetson or PC

 NATIVE TOPICS (standard ROS2, zero conversion)
 ─────────────────────────────────────────────
 /utlidar/robot_odom  (nav_msgs/Odometry, 150Hz)
     ├─► Go2TfBroadcaster ──► TF odom→base_link
     └─► Nav2 (controller_server, bt_navigator, velocity_smoother)

 /utlidar/imu  (sensor_msgs/Imu, 250Hz)
     └─► Available to all nodes directly

 /utlidar/cloud_deskewed  (sensor_msgs/PointCloud2, 15Hz)
     └─► aggregator ──► pointcloud_to_laserscan ──► /scan

 BRIDGE TOPICS (robot doesn't provide natively)
 ────────────────────────────────────────────────
 /lf/lowstate  (unitree_go/LowState)
     └─► Go2JointState ──► /joint_states

 /cmd_vel_out  (geometry_msgs/Twist)
     └─► Go2CmdVelBridge ──► /api/sport/request (Move API)

 /joy  (sensor_msgs/Joy)
     └─► Go2CmdVelBridge ──► /api/sport/request (StandUp/Down/Stop)

 CAMERA (GStreamer H.264 RTP multicast)
 ────────────────────────────────────────
 UDP 230.1.1.1:1720
     └─► go2_gstreamer ──► /frontcamera/compressed (CompressedImage)
         (jetson: nvv4l2decoder + reader thread, pc: avdec_h264)
```

### TF Tree

```
map ──► odom ──► base_link ──► [12 leg joints + imu + utlidar_imu + utlidar_lidar + camera]
       ▲           ▲
  AMCL/SLAM    Go2TfBroadcaster + robot_state_publisher
```

---

## Quick Start

### System Dependencies

```bash
sudo apt install \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-rosidl-generator-dds-idl \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-twist-mux ros-humble-teleop-twist-joy ros-humble-joy \
  ros-humble-robot-statepublisher ros-humble-xacro ros-humble-tf2-ros \
  ros-humble-image-transport ros-humble-compressed-image-transport \
  libopencv-dev libyaml-cpp-dev nlohmann-json3-dev \
  gstreamer1.0-plugins-base-apps gstreamer1.0-libav
```

### Build

```bash
source /opt/ros/humble/setup.bash
git submodule update --init --recursive
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
ln -sf build/compile_commands.json compile_commands.json
source install/setup.bash
```

### Launch

```bash
# Full bringup (driver + camera + URDF + lidar pipeline + teleop)
ros2 launch go2_bringup go2_bringup.launch.py

# SLAM mapping
ros2 launch go2_bringup go2_mapping.launch.py

# Navigation with default map
ros2 launch go2_bringup go2_navigation.launch.py

# Navigation with custom map
ros2 launch go2_bringup go2_navigation.launch.py map:=$(ros2 pkg prefix go2_navigation)/share/go2_navigation/maps/studio.yaml

# Remote teleop only (no lidar pipeline)
ros2 launch go2_bringup go2_remote.launch.py

# Remote teleop with ELRS CRSF receiver enabled
ros2 launch go2_bringup go2_remote.launch.py elrs:=true elrs_device:=/dev/ttyTHS1

# ELRS receiver only (bringup package launch)
ros2 launch go2_bringup go2_elrs.launch.py device:=/dev/ttyTHS1
```

### Launch Arguments

The primary bringup launch files share these arguments unless noted otherwise:

| Arg | Default | Values | Effect |
|---|---|---|---|
| `platform` | `jetson` | `jetson`, `pc` | Selects CycloneDDS XML, gstreamer config, and enables/disables RViz |
| `camera` | `true` | `true`, `false` | Enable/disable front camera gstreamer node |
| `mqtt` | `false` | `true`, `false` | When true, disables joy_node and teleop (use MQTT bridge instead) |
| `elrs` | `false` | `true`, `false` | Enable the CRSF UART receiver node; supported by remote, full bringup, and navigation launches |
| `elrs_device` | `/dev/ttyTHS1` | Linux UART path | Receiver serial device; supported by remote, full bringup, and navigation launches |

`go2_mapping.launch.py` does not expose or forward `elrs` or `elrs_device`.

`go2_elrs.launch.py` starts only the CRSF receiver node and accepts `device` and `config` arguments.

`go2_navigation.launch.py` additionally accepts:

| Arg | Default | Description |
|---|---|---|
| `map` | `lobby.yaml` | Path to map yaml file |

**Platform behavior:**

| | `jetson` | `pc` |
|---|---|---|
| CycloneDDS | `cyclonedds_jetson.xml` (`enP8p1s0` only) | `cyclonedds_pc.xml` |
| Gstreamer | `gstreamer_jetson.yaml` (nvv4l2decoder HW) | `gstreamer_pc.yaml` (avdec_h264 SW) |
| RViz | Off | On |

The Jetson config lists only the robot Ethernet interface, so remote teleop never depends on Wi-Fi being up at boot. As a result the Jetson's ROS graph is not reachable from the PC over Wi-Fi; list `wlP1p1s0` and a PC peer in `cyclonedds_jetson.xml` to change that.

**Examples:**

```bash
# PC deployment
ros2 launch go2_bringup go2_navigation.launch.py platform:=pc

# Jetson, no camera, MQTT control
ros2 launch go2_bringup go2_bringup.launch.py camera:=false mqtt:=true

# PC remote teleop, no camera
ros2 launch go2_bringup go2_remote.launch.py platform:=pc camera:=false
```

---

## Autostart (systemd)

Run a launch mode automatically when the machine boots. Designed for the Jetson, where `systemd/go2-remote-elrs.service` starts `go2_remote.launch.py elrs:=true` as root (the launch's own `elrs_device` default, `/dev/ttyTHS1`, applies).

### Install

```bash
cd <workspace root>
colcon build --symlink-install         # workspace must be built first
sudo ./systemd/install-service.sh      # installs, enables and starts go2-remote-elrs
```

`install-service.sh` renders `@WS_ROOT@` from the unit template into `/etc/systemd/system/go2-remote-elrs.service`, seeds `/etc/default/go2-remote-elrs` from `systemd/go2-remote-elrs.env` (only when absent, so machine-local edits survive reinstalls), then enables the service at boot. Other service names can be passed as arguments (`sudo ./systemd/install-service.sh <name>`); `uninstall-service.sh` removes them.

### Operate

```bash
systemctl status go2-remote-elrs       # is it running?
journalctl -u go2-remote-elrs -f       # live logs (all node output, like the terminal)
sudo systemctl restart go2-remote-elrs
sudo systemctl stop go2-remote-elrs    # SIGINT -> graceful node shutdown
sudo ./systemd/uninstall-service.sh    # remove (keeps /etc/default config)
```

`uninstall-service.sh` disables the service at boot, stops it and removes the unit file; the workspace is not touched. Add `--purge` to delete `/etc/default/go2-remote-elrs` as well.

### Configure

Edit `/etc/default/go2-remote-elrs`, then `sudo systemctl restart go2-remote-elrs`:

| Variable | Default | Purpose |
|---|---|---|
| `GO2_NET_IFACE` | `enP8p1s0` | Interface the wrapper waits on before launching; must match `cyclonedds_jetson.xml`. Set empty to skip the wait (e.g. on a PC). |
| `GO2_NET_WAIT_SEC` | `120` | Max seconds to wait for the interface to get an IPv4 address |

The CRSF receiver UART is not a service setting: the launch file's default is used (`elrs_device` = `/dev/ttyTHS1` in `go2_remote.launch.py`). To use another UART for this service only, add `elrs_device:=/dev/tty...` with the literal path to `ExecStart` in `systemd/go2-remote-elrs.service` and re-run `install-service.sh`.

### How it works

- systemd does not read `.bashrc`, so `systemd/go2_launch.sh` sources `/opt/ros/humble/setup.bash` and the workspace overlay, then `exec`s `ros2 launch -n -a go2_bringup ...` — the launch becomes the service's main PID and every node's output lands in journald.
- Boot ordering: starts after `network-online.target` plus a best-effort wait until `enP8p1s0` has an IPv4 address, because CycloneDDS binds to explicit interface names, never re-scans, and refuses to create a node while a listed interface has no IPv4 address yet. Boot races are tolerated anyway: `crsf_receiver_node` retries opening the UART and `joy_node` waits for the joystick device.
- Stop path: `KillSignal=SIGINT` + `TimeoutStopSec=20` → `ros2 launch` shuts nodes down gracefully (SIGINT, then SIGTERM after 5 s, SIGKILL after another 5 s).
- Restarts: `Restart=always` after 3 s with no start limit. `ros2 launch` (Humble) exits 0 even when every node has died, so `on-failure` would never restart the service; with `always`, a start that fails at boot (e.g. the interface was not ready yet) is retried until the nodes come up.
- The launch does not wait for the robot: nodes start idle and CycloneDDS discovers the robot as soon as it is up (it probes `192.168.123.161` every second). While the robot is still booting, the repeating `GetBrightness returned an invalid or stale response` warnings are harmless.

### Adding another mode

The launch files overlap (`go2_navigation.launch.py` also runs `go2_driver_node` + `twist_mux`), so services are mutually exclusive modes: at most one may be enabled for boot; start others on demand with `sudo systemctl start <name>` (stops the running mode via `Conflicts=`).

1. Copy `go2-remote-elrs.service` and `go2-remote-elrs.env` to the new names.
2. Adjust name, description, and `ExecStart` (launch file + arguments).
3. In **both** units add `Conflicts=<other-mode>.service` and extend `After=` with it, so switching stops the old mode before starting the new one.
4. `sudo ./systemd/install-service.sh <name>` — no other changes needed. Keep the unwanted boot mode disabled.

**Safety:** on graceful shutdown (`systemctl stop/restart`, reboot, Ctrl+C), `Go2CmdVelBridge` sends `StopMove` (sport API 1003) when its last `/cmd_vel_out` command requested motion, so the robot stops and stays standing. Disable with the `stop_move_on_shutdown` driver parameter. Not covered: `SIGKILL` (start timeout/OOM), node crashes, power loss, or the Ethernet cable being pulled while moving — those need a robot-side failsafe.

---

## Packages

### go2_sdk

Vendor message definitions from the official [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2) repo, trimmed to only what the Go2 needs:
- `unitree_go` — `SportModeState`, `LowState`, `LowCmd`, `WirelessController`, `IMUState`, `MotorState`
- `unitree_api` — `Request`, `Response` (sport API)

### go2_description

URDF (`go2.urdf`), collision meshes (DAE), and a display launch for visualizing the robot model. Sensor frames defined as fixed joints from `base_link`:

| Frame | Offset from base_link |
|---|---|
| `utlidar_lidar` | `(0.289, 0, -0.047)` pitch=2.8782 rad |
| `utlidar_imu` | `(-0.026, 0, 0.042)` |
| `imu` | `(0, 0, 0)` |
| `front_camera` | Head link offset |

### go2_controller

C++ nodes and utilities. OOP class-based design.

**`go2_driver_node`** — Single composition root containing:
- `Go2TfBroadcaster` — Subscribes `/utlidar/robot_odom`, broadcasts TF `odom->base_link`
- `Go2JointState` — Subscribes `/lf/lowstate`, publishes `/joint_states`
- `Go2CmdVelBridge` — Subscribes `/cmd_vel_out` + `/joy`; mux output is its sole velocity input; sends `StopMove` on graceful shutdown when motion was last commanded (`stop_move_on_shutdown`, default true)
- `Go2SportClient` — Sport API request builder (Move, StandUp, StandDown, StopMove, etc.)

**`go2_gstreamer`** — Front camera node. Single executable, dual platform:
- `platform:=jetson` — `nvv4l2decoder` hardware decode, dedicated reader thread, low-latency config
- `platform:=pc` — `avdec_h264` software decode, single-threaded

**Configs:**

| File | Purpose |
|---|---|
| `gstreamer_jetson.yaml` / `gstreamer_pc.yaml` | Camera params per platform |
| `cyclonedds_jetson.xml` / `cyclonedds_pc.xml` | CycloneDDS network config per platform |
| `twist_mux.yaml` | ELRS (30) > enabled joystick (20) > Nav2 (10) velocity arbitration |
| `joystick.yaml` | Joy node device config |

### ELRS CRSF Remote

The optional `go2_elrs` C++ node reads CRSF RC-channel frames from UART1 at 420000 baud and publishes a dedicated Twist input. It can be started by itself with `go2_bringup go2_elrs.launch.py`, or included in the remote, full bringup, and navigation launch paths when `elrs:=true`. Launch files are collected in `go2_bringup`; the `go2_elrs` package provides the receiver executable and configuration.

| Receiver channel | Function |
|---|---|
| CH1 | Lateral velocity (`Twist.linear.y`) |
| CH2 | Forward/backward velocity (`Twist.linear.x`) |
| CH3 | Yaw rate (`Twist.angular.z`) |
| CH4 | Yaw speed cap potentiometer |
| CH5 | Three-position enable switch; **high enables**, low/middle disable |
| CH6 | Translation speed cap potentiometer |
| CH7 | Momentary StandUp button |
| CH8 | Momentary StandDown (sit) button |

The defaults in `src/go2_elrs/config/crsf_receiver.yaml` assume CRSF channel values of 172/992/1811 for minimum/center/maximum and pot endpoints 172/1811. These are starting values, not a substitute for checking the transmitter's actual endpoints and axis directions. Adjust calibration, inversion, deadband, and speed limits there. CH4 (yaw) and CH6 (translation) map linearly from configured minimum to maximum speed caps. The translation speed cap bounds the combined planar velocity magnitude.

CH7 and CH8 generate one-shot StandUp (API 1004) and StandDown/sit (API 1005) events. These buttons are active-low: the defaults treat raw CRSF values at or below 400 as pressed and values at or above 1500 as released; verify these raw readings against the transmitter before enabling robot motion. Both actions require fresh CRSF frames and CH5 high. They are debounced and disarmed until both buttons have been observed released after receiver startup, CH5 disable, stale input, or UART reconnect; holding a button does not repeat the command, and simultaneous button edges in one frame are rejected. The controller accepts the first StandUp or StandDown request immediately, then blocks either posture action for five seconds. This is a send-time blind lockout, not confirmation that the robot completed the transition; requests are not queued. Hello/Content retain their separate two-second action cooldown. StandUp schedules BalanceStand after two seconds; any StandDown event cancels a pending BalanceStand, even when the StandDown request is blocked by the posture lockout.

Only valid channel frames younger than `frame_timeout_sec` are accepted. With CH5 not high, invalid/stale data, or UART loss, the node sends a zero transition and stops refreshing its mux input; after the mux timeout, lower-priority joystick/navigation inputs can resume. With the current 0.25-second frame timeout and 0.25-second ELRS mux timeout, failover takes roughly 0.5 seconds after the last fresh frame, plus timer scheduling/jitter. This is source failover, not an emergency stop that blocks every other source. ELRS is highest priority while active; the existing Start/Select joystick enable toggle is retained, and joystick velocity is gated into the mux rather than sent directly to the robot. Sport actions are sent by the controller only when its driver node is running; the standalone ELRS launch starts only the receiver.

Jetson UART device-tree/pin configuration and 3.3 V UART wiring must be verified for the target carrier. Ensure the user running ROS can access the device (commonly via the `dialout` group), and do not connect 5 V UART signals directly. Test channel directions, speed limits, CH5 positions, stale-frame behavior, and mux failover with the robot safely restrained before enabling motion.

### go2_navigation

SLAM Toolbox and Nav2 configuration. All topic references point to native robot topics:

| Config | Key Settings |
|---|---|
| `nav2_params.yaml` | `odom_topic: /utlidar/robot_odom`, `scan_topic: /scan`, DWB controller, SmacPlanner2D |
| `slam_params.yaml` | `odom_frame: odom`, `scan_topic: /scan`, Ceres solver, loop closing enabled |
| `pointcloud_to_laserscan.yaml` | `target_frame: base_link`, full 360° scan, range 0.1–10m |

**12 maps** included: `lobby`, `studio`, `stair`, `FullMap`, and variants.

### go2_bringup

Launch files using OOP `Go2LaunchConfig` + `Go2NodeFactory` pattern. All config file paths centralized in `Go2LaunchConfig.configs` dict.

| Launch | Description | Brings Up |
|---|---|---|
| `go2_bringup.launch.py` | Base bringup | Driver + camera + URDF + aggregator + laserscan + teleop |
| `go2_mapping.launch.py` | SLAM mapping | Bringup + SLAM Toolbox + RViz (pc only) |
| `go2_navigation.launch.py` | Autonomous nav | Bringup + Nav2 + AMCL + RViz (pc only) |
| `go2_remote.launch.py` | Manual control | Driver + camera + teleop only |

### pointcloud2_aggregator

Git submodule. Aggregates partial scans from `/utlidar/cloud_deskewed` into full 360° scan at `/utlidar/cloud_deskewed_aggregated`.

---

## Topic Reference

### Robot → PC (Native)

| Topic | Type | Hz | Used By |
|---|---|---|---|
| `/utlidar/robot_odom` | `nav_msgs/Odometry` | 150 | TF broadcaster, Nav2 |
| `/utlidar/imu` | `sensor_msgs/Imu` | 250 | Available directly |
| `/utlidar/cloud_deskewed` | `sensor_msgs/PointCloud2` | 15 | Aggregator → laserscan → `/scan` |
| `/lf/lowstate` | `unitree_go/LowState` | 20 | Go2JointState → `/joint_states` |
| `/lf/sportmodestate` | `unitree_go/SportModeState` | 50 | Monitoring only |
| `/wirelesscontroller` | `unitree_go/WirelessController` | — | Monitoring only |

### PC → Robot (Bridge)

| Topic | Type | Published By |
|---|---|---|
| `/api/sport/request` | `unitree_api/Request` | Go2CmdVelBridge |
| `/joint_states` | `sensor_msgs/JointState` | Go2JointState |
| `/frontcamera/compressed` | `sensor_msgs/CompressedImage` | go2_gstreamer |

### Internal Pipeline

| Topic | Description |
|---|---|
| `/cmd_vel_joy_raw` | teleop_twist_joy output before Start/Select gating |
| `/cmd_vel_joy` | enabled joystick input to twist_mux |
| `/cmd_vel_elrs` | ELRS CRSF receiver input to twist_mux |
| `/cmd_vel_nav` | Nav2 collision-monitor velocity input |
| `/cmd_vel_out` | twist_mux merged output → Go2CmdVelBridge input |
| `/scan` | pointcloud_to_laserscan output → Nav2/SLAM input |

---

## Velocity Flow

```
ELRS CH5 high ─► /cmd_vel_elrs (priority 30) ─┐
Enabled joystick ─► /cmd_vel_joy (priority 20) ├─► twist_mux ─► /cmd_vel_out ─► Go2CmdVelBridge ─► Robot
Nav2 ────────────► /cmd_vel_nav (priority 10) ─┘
```

---

## Motor & Sensor Reference

- Motor index: 0-2=FL(hip,thigh,calf), 3-5=FR, 6-8=RL, 9-11=RR
- Native odom `frame_id`: `odom`, `child_frame_id`: `base_link`
- Quaternion order: [w, x, y, z]

## Complete DDS Reference

See [NATIVE-TOPICS.md](./NATIVE-TOPICS.md) for the full list of ~90 robot DDS topics.
