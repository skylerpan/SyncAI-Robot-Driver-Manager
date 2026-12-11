# syncai_driver_manager (Rust)

The ROS 2 package `syncai_driver_manager`, written with [`ros2_rust`](https://github.com/ros2-rust/ros2_rust)
(`rclrs`), plus a Docker environment for developing it on its own.

**This repo is itself a single colcon package** (`package.xml` / `Cargo.toml` live at the root).
Like SyncAI-Robot-Backend, it is pulled into SyncAI-Robot-Workspace with vcstool as
`src/syncai_driver_manager`; see [Using it in SyncAI-Robot-Workspace](#using-it-in-syncai-robot-workspace).

## Why Docker

ROS 2 has no official macOS support (binaries are only provided for Ubuntu / Windows), and building
ROS 2 + `rclrs` natively on macOS tends to get stuck on dependencies. So the whole environment is
packaged into a Linux container: **edit code on the host, build and run inside the container**.

What the container provides:

| Item | Notes |
| --- | --- |
| ROS 2 Humble | LTS release (supported until 2027-05), `ros-base`, on Ubuntu 22.04 |
| Rust 1.85 | The minimum version `rclrs` requires |
| `colcon-cargo` / `colcon-ros-cargo` | Teach `colcon` about `ament_cargo` packages |
| `rosidl_rust` | The generator that turns `.msg` files into Rust types |
| Non-root user `ros` | uid/gid 1000 with passwordless `sudo`, so mounted files never end up owned by root |
| `rclrs` (from source) | `rclrs` 0.7.0 on crates.io depends on `rosidl_runtime_rs` ^0.6, but the generator on the main branch emits 0.7 and mixing them does not compile, so `rclrs` is built from source too |
| Rebuilt message packages | The apt message packages have no Rust bindings, so `std_msgs`, `example_interfaces`, etc. are rebuilt from source |

All of the above lives in the underlay workspace `/opt/ros2_rust_underlay` inside the image and is
sourced automatically when you enter the container.

## Quick start (VS Code Dev Container)

The only development environment is the Dev Container (`.devcontainer/`); there is no Makefile or
docker-compose. Once the package is in SyncAI-Robot-Workspace it is built with the Workspace's own
image, so this setup is only for developing this repo on its own.

1. Install the VS Code [Dev Containers](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers) extension
2. Open this repo in VS Code and run **Dev Containers: Reopen in Container**
3. The first run builds the image (slow, since message packages are compiled from source); later
   runs open instantly. After the container is created, `postCreateCommand` automatically
   `vcs import`s the shared message package `syncai_common` and runs `colcon build` once
4. Run the node from a VS Code terminal (the namespace comes from `robot_id` in
   `~/robot_ws/config/system.ini`, falling back to `default_robot`):

```bash
ros2 launch syncai_driver_manager driver_manager.launch.py
```

Without VS Code, use the [devcontainer CLI](https://github.com/devcontainers/cli):
`devcontainer up --workspace-folder .`, then `docker exec -it syncai-ros2-rust bash -l`.

The G23's addresses in `params/models/g23.yaml` are the real robot's (receive on
`192.168.1.103:40041`, send to `192.168.1.120:40020`); the code defaults without any params
file are `0.0.0.0:40041` and `192.168.1.120:40020`. Without that NIC the bind fails and the node
exits. When not connected to the robot, use loopback:

```bash
ros2 run syncai_driver_manager driver_manager_node --ros-args -r __ns:=/default_robot \
    -p telemetry_recv_ip:=127.0.0.1 -p command_target_ip:=127.0.0.1
```

In another terminal, check it with the ROS 2 CLI:

```bash
ros2 topic list
ros2 service call /default_robot/set_motion_key syncai_common/srv/SetMotionKey "{key: '0'}"
ros2 topic echo /default_robot/battery_state
```

The node's interface (topics / services / parameters / UDP packet format) is identical to the C++
`syncai_driver_manager` in SyncAI-Robot-Workspace; see that README for details.

### Dev Container configuration

| File | Purpose |
| --- | --- |
| `Dockerfile` | ROS 2 + Rust + rclrs dependencies (the build context is `.devcontainer/`) |
| `entrypoint.sh` / `setup_env.sh` | Source in order: ROS 2 → underlay → workspace |
| `devcontainer.json` | Build args, volumes, host network, environment variables, VS Code extensions and settings |

Notes:

* The container name is fixed to `syncai-ros2-rust`, so `docker exec syncai-ros2-rust ...` works
  from the host.
* It uses the host network (UDP and DDS go over the physical NIC / lo). `ROS_DOMAIN_ID` defaults to
  2 and the RMW is cyclonedds; both are in `containerEnv` in `devcontainer.json`.
* `/workspace` is the named volume `syncai-ros2-rust_workspace`; the cargo cache and the Claude Code
  settings each have a volume too, so they survive container rebuilds. To start from scratch,
  `docker volume rm syncai-ros2-rust_workspace`.
* rust-analyzer only works after one `colcon build`: the message crates are wired in by
  `colcon-ros-cargo` at build time (`postCreateCommand` already does this).

### Common commands (inside the container)

```bash
cd /workspace && colcon build --symlink-install            # build
cd /workspace/src/syncai_driver_manager
cargo fmt                                                  # format (CI uses --check)
cargo clippy --target-dir /workspace/build/.clippy --all-targets
cargo test --target-dir /workspace/build/.clippy
```

## Project layout

```
.                           # = the ROS 2 package syncai_driver_manager (build_type: ament_cargo)
├── package.xml
├── Cargo.toml / Cargo.lock
├── rustfmt.toml / clippy.toml / .editorconfig  # formatting and lint settings
├── launch/driver_manager.launch.py   # robot_id (namespace) and robot_model (params file) from system.ini
├── params/driver_manager_params.yaml # what every model shares: the monitor's period and timeouts
├── params/models/g23.yaml  # G23: protocol, UDP addresses, Livox topics, velocity correction gains
├── params/models/m20.yaml  # Lynx M20: protocol, motion host, axis full scale, battery and monitor topics
├── params/models/lite3.yaml # Lite3: protocol, motion host, state port, cmd_timeout
├── src/
│   ├── main.rs
│   └── driver_manager_node/
│       ├── mod.rs          # wiring: robot_protocol → that robot's open() → workers / services / monitor
│       ├── driver.rs       # trait RobotDriver: what cmd_vel and the services ask of either robot
│       ├── service.rs      # set_motion_key / set_policy_mode / set_speed_scale / set_safety_lock
│       ├── subscriber.rs   # cmd_vel
│       ├── safety.rs       # SafetyLock and its safety_locked topic
│       ├── battery.rs      # one Battery from either robot -> battery_state
│       ├── parameters.rs   # robot_protocol, the monitor's parameters, the shared declare helpers
│       ├── health.rs       # pure sensor bookkeeping: rates, statuses, the stdout table
│       ├── monitor.rs      # lidar / camera subscriptions + the status-table thread
│       ├── concurrency.rs  # BackgroundThread (stopped and joined on drop), poison-tolerant lock
│       ├── udp.rs          # connected socket, receive timeout
│       ├── g23/            # the G23: G23Driver (mod.rs) and
│       │   ├── protocol.rs   # pure: command lines, the controller's text replies, mode numbers
│       │   ├── command.rs    # CommandLink (the only sender, a lock around the commander) and the commander
│       │   ├── telemetry.rs  # receives replies, publishes them as ROS messages, ticks the commander
│       │   └── parameters.rs # UDP endpoints, scale_*
│       ├── m20/            # the Lynx M20: open() (mod.rs) and
│       │   ├── protocol.rs   # pure header + JSON functions; cargo test needs no ROS
│       │   ├── link.rs       # M20Link (the driver): heartbeat, 20 Hz axis command, status log
│       │   ├── battery.rs    # pure: the battery packs -> one Battery
│       │   ├── battery_forwarder.rs # /BATTERY_DATA -> battery_state
│       │   └── parameters.rs # motion host, max_*, cmd_timeout, battery_topic
│       ├── lite3/          # the Lite3: open() (mod.rs) and
│       │   ├── protocol.rs   # pure SimpleCMD / ComplexCMD packets; cargo test needs no ROS
│       │   ├── link.rs       # Lite3Link (the driver): heartbeat, nav mode, 20 Hz velocity, state count
│       │   └── parameters.rs # motion host, state_port, cmd_timeout
│       └── */tests/        # unit tests beside each module (included with #[path])
│
│   # Only for developing this repo on its own; SyncAI-Robot-Workspace does not use these
├── interface.repos         # vcstool list: where the shared syncai_common messages come from
└── .devcontainer/          # Dockerfile + devcontainer.json
    ├── livox_msgs/         # messages-only livox_ros_driver2 + import_livox_msgs.sh
    └── drdds_msgs/         # the three drdds messages the M20 battery needs + import_drdds_msgs.sh
```

The workspace inside the container looks like this, matching the paths in SyncAI-Robot-Workspace:

```
/workspace/                     # named volume syncai-ros2-rust_workspace
├── build/ install/ log/ .cargo/
└── src/
    ├── syncai_common/          # shared messages, vcs-imported by postCreateCommand
    ├── livox_ros_driver2/      # messages only, from .devcontainer/livox_msgs (postCreateCommand)
    ├── drdds/                  # BatteryData messages only, from .devcontainer/drdds_msgs (postCreateCommand)
    └── syncai_driver_manager/  # bind mount: this repo
```

## Using it in SyncAI-Robot-Workspace

The Workspace pulls this repo into `src/syncai_driver_manager` with vcstool (replacing the C++
version; the two packages share a name and cannot coexist):

```yaml
repositories:
  src/syncai_driver_manager:
    type: git
    url: https://github.com/chungweeeei/SyncAI-Robot-Driver-Manager.git
    version: main
```

`syncai_common` comes from the Workspace's own `interface.repos` and `livox_ros_driver2` from its
`third-party.repos` (the real driver, built against Livox-SDK2); this repo's `interface.repos` and
`.devcontainer/` are not used there (colcon only looks at `package.xml`). The Workspace image needs
the Rust toolchain, `colcon-ros-cargo` and the rclrs dependencies.

## The syncai_driver_manager node

The boundary between ROS 2 and the low-level controller: on a G23, text commands go out over UDP
and the controller's text replies come back on the same socket (see "The G23's controller"
below). It is a Rust port of the C++ (rclcpp)
`syncai_driver_manager` in SyncAI-Robot-Workspace, and **its external interface is deliberately
identical**: the node name `driver_manager`, the executable `driver_manager_node`, parameter names,
topics, message types, QoS and service names are all the same, except for the `safety_locked` topic
(added) and the `set_safety_lock` service (replaces `reset_safety`); see the differences below.
Anything that calls `reset_safety` must switch to `set_safety_lock`. For behavioural details
such as the packet format, the motion key table and where the velocity correction comes from, the
C++ README is authoritative.

| Direction | Interface |
| --- | --- |
| Publishes | `imu` (`syncai_common/IMUState`, SensorData), `motor_states` (`syncai_common/MotorStates`, SensorData), `motor_states_low_rate` (the same messages thinned to 20 Hz, SensorData; what `syncai_robot_state` and the backend subscribe — `motor_states` follows the controller: 200 Hz from its sensor stream, 20 Hz from its text replies without it), `battery_state` (`sensor_msgs/BatteryState`, reliable depth 10), `mode` (`std_msgs/Int32MultiArray`, reliable depth 10), `safety_locked` (`std_msgs/Bool`, reliable + transient local depth 1; published at startup and whenever the safety lock changes; **Rust-only addition**, not in the C++ version), M20 only: `charge_status` (`std_msgs/UInt8`, reliable + transient local depth 1; see "Driving a Lynx M20") and `driver_status` (`syncai_common/DriverStatus`, the same QoS; "What the M20 says of its own health") |
| Subscribes | `cmd_vel` (`geometry_msgs/Twist`) → `vel vx vy wz`; dropped (nothing sent) while the safety lock is engaged, and on a G23 held back during a motion-key sequence, a stop and an unlock. For the sensor monitor only (**Rust-only addition**, counted, never used): `monitor_lidar_topic` (default `livox/lidar`, `livox_ros_driver2/CustomMsg` or `sensor_msgs/PointCloud2` by `monitor_lidar_type`), `monitor_imu_topic` (default `livox/imu`, `sensor_msgs/Imu`), `image_raw/compressed` (`sensor_msgs/CompressedImage`), all best-effort |
| Services | `set_motion_key`, `set_policy_mode`, `set_speed_scale`, `set_safety_lock` (`std_srvs/SetBool`: `true` engages the safety lock without sending any command, `false` releases it **and, on a G23, always asks the controller to clear its own stop** (`reset` or `resume`, by the stop's reason; an M20 has none and is sent nothing); **replaces the C++ version's `reset_safety`** (`std_srvs/Trigger`), so callers of `reset_safety` must switch) |
| Parameters | `robot_protocol` (`g23` / `m20` / `lite3`, read-only, declared first: only that robot's own parameters are declared). G23 only: `telemetry_recv_ip/port`, `command_target_ip/port`, `stream_handshake_port` (read-only), `scale_fwd` / `scale_back` / `scale_left` / `scale_right` / `scale_turn_l` / `scale_turn_r` (>= 0, changeable at runtime with `ros2 param set` or `set_speed_scale`; never written back to the YAML). M20 only: `motion_host_ip/port`, `max_vx` / `max_vy` / `max_wz`, `cmd_timeout`, `battery_topic` (read-only; see "Driving a Lynx M20"). Lite3 only: `motion_host_ip/port`, `state_port`, `cmd_timeout` (read-only; see "Driving a Lite3"). All: `monitor_report_period` / `monitor_telemetry_timeout` / `monitor_lidar_timeout` / `monitor_imu_timeout` / `monitor_camera_timeout` / `monitor_command_idle` (seconds, read-only; see below), `monitor_lidar_topic` / `monitor_lidar_type` / `monitor_imu_topic` (read-only; see below) |

### Params files and robot models

The launch passes two files, the second winning key by key:

| File | Holds |
| --- | --- |
| `params/driver_manager_params.yaml` (`params_file:=`) | what every model shares: the sensor monitor's period and timeouts |
| `params/models/<robot_model>.yaml` | everything that is one robot's: `g23.yaml` the protocol, UDP endpoints, Livox topics and velocity scales; `m20.yaml` the protocol, motion host, axis full scale, and the battery and monitor topics; `lite3.yaml` the protocol, motion host, state port and cmd_vel timeout |

`<robot_model>` is `[system] robot_model` of the system INI, read as `g23` (with a warning) when the
key is missing, as the Workspace's own launches read it. **A model with no file is refused**: the
launch raises instead of starting the node on the code defaults (telemetry `0.0.0.0:40041`, every
scale 1.0), which would bind, look healthy and never hear the controller. Adding a model means
adding its file here.

Run without the launch (`ros2 run`), only the code defaults apply, and they are not robot01's for
the G23 keys either; pass the model file with `--params-file` or the values with `-p`.

### Driving a Lynx M20 (`robot_protocol: m20`)

The same node drives DEEP Robotics' Lynx M20 when `robot_protocol` is `m20`. The launch sets it by
loading `params/models/m20.yaml` after the factory params when the system INI's
`[system] robot_model` is `m20`, so the session spec is the same for both robots. The ROS
interface does not change; what is behind it does:

| ROS call | Sent to the M20 (UDP `motion_host_ip:motion_host_port`, 16-byte header + JSON) |
| --- | --- |
| `set_motion_key "0"` (stand) | axis zero, usage mode Regular (`1101/5 Mode 0`), then motion state `2/22 MotionParam 1` |
| `set_motion_key "2"` (lie down) | axis zero, then `2/22 MotionParam 4` |
| `set_motion_key "4"` (ESTOP) | axis zero, then `2/22 MotionParam 2` (Soft Emergency Stop). As on the G23 it is one command: the socket to the robot, the heartbeat and the axis path stay up (a later cmd_vel is forwarded again, a stand reaches the robot without a restart), the safety lock is not engaged by it and does not hold it back |
| `cmd_vel` | axis command `2/21`: X = `linear.x / max_vx`, Y = `linear.y / max_vy`, Yaw = `angular.z / max_wz`, each clamped to [-1, 1]; re-sent at 20 Hz while younger than `cmd_timeout`, then zero three times |
| `set_policy_mode 0` (flat) / `1` (stairs) | gait switch `2/23 GaitParam` 0x1001 (Basic) / 0x1003 (Stair), the standard gaits; sent once, the axis command untouched. Refused (`LOCKED`) while the safety lock is engaged |
| `set_safety_lock` | nothing sent, either way. The lock is this node's and works as on the G23: `true` engages it (cmd_vel is dropped; motion keys but "4", and `set_policy_mode`, answer `LOCKED`), `false` releases it. The M20's protocol has no counterpart of the G23's `reset` / `resume`, so there is no controller stop to clear. A cmd_vel still being re-sent when the lock engages stops `cmd_timeout` later, by the link's own watchdog |
| every other motion key, every other `set_policy_mode` | nothing sent; `success: false` |
| `set_speed_scale` | nothing changed; `success: false` |

**The yaw dead band is not compensated here.** The M20's gait does not turn below about
0.5 rad/s (a yaw axis of 0.25 at `max_wz` 2.0) and jumps to 0.3-0.5 rad/s at 0.6 (robot01,
open-loop steps in the Basic gait). `syncai_controller`'s MPPI predicts with that measured
response (`FollowPath.yaw_response`), which needs `angular.z` sent as asked, so this node
forwards it unchanged. An inverse table in this node was tried and removed (c02aa2f, 5eecd61):
it cannot straighten a response that jumps, only move the jump to its threshold, and MPPI
weaved on a straight line.

A heartbeat (`100/100`) goes out every 500 ms from start-up, followed once by Regular mode: the
robot reports its status only to an address that keeps sending heartbeats, and honours axis
commands only in Regular mode. The node logs each change of the reported `MotionState` (e.g.
`[M20] MotionState 1 (stand)`) and `Gait` (`[M20] Gait 4099 (stair)`: robot01 reports the
`GaitParam` it was sent, 0x1001 / 0x1003, where DEEP Robotics' keyboard script reads 1 / 14, and
both are named; how a `set_policy_mode` is checked) and `Charge` (`[M20] Charge 1 (entering dock)`),
which it also publishes, on each change, on the latched `charge_status` (`std_msgs/UInt8`: 0 idle,
1 entering the dock, 2 charging, 3 exiting the dock, 4 error, 5 on the dock but not charging;
manual 1.3.1.1 — how a docking started on the robot's own DDS service `/CHARGE` is followed; this
node does not start one: robot01 never answered the UDP `2/24` of an old manual's appendix, and
while docking it reports `Gait` 0x3001 / 0x3004), and counts the robot's datagrams in the monitor's telemetry row;
it publishes none of the other G23 topics (`imu`, `motor_states`, `mode`), and opens neither G23
socket.

`battery_state` is published on both robots, the same `sensor_msgs/BatteryState` on the same topic
with the same QoS, so `syncai_robot_state` and charge.xml's `WaitForCharging` need not know which
robot they read. On the M20 it comes from the vendor's `/BATTERY_DATA` (`drdds/msg/BatteryData`,
1 Hz, `battery_topic`; absolute, the vendor's stack has no namespace), one entry per pack. The M20
has two packs in parallel, combined into one battery (`m20/battery.rs`):

| `BatteryState` | G23 (`kind=state` replies) | M20 (`/BATTERY_DATA`, both packs) |
| --- | --- | --- |
| `voltage` | the pack's | the mean of the packs' |
| `current` | the pack's | the sum (negative while discharging) |
| `percentage` | the BMS's soc / 100 | the packs' `battery_level`, weighted by nominal capacity, / 100 |
| `charge` / `design_capacity` | NaN | the sums of `remaining_capacity` / `nominal_capacity` [Ah] |
| `temperature` | mean of the thermistors that read | the same, over both packs |
| `power_supply_status` | from the current, 0.1 A deadband | the same, on the summed current |
| `cell_voltage` | the 8 cells when sent | empty (not reported) |
| `header.stamp` | our clock | our clock (the vendor's stamp is zero) |

A pack slot reading 0 V is left out; with no pack at all nothing is published (a warning every
10 s) rather than an empty battery. robot01, lying, 2026-11-24: 73.5 V, -2.1 A, 48.5 % (packs at
52 % and 45 %), 4.69 of 9.00 Ah.

`max_*` are unmeasured: the defaults (2.0 m/s, 1.0 m/s, 2.0 rad/s) are chosen so a command
maps to a smaller fraction of full speed than intended, never a larger one. The protocol source is
the "Lynx M20 Series Software Development Manual (Beta)" V0.0.9-0; the ASDU's `Time` is sent in
UTC, not local time, for want of a time zone database in std.

Testing without the robot: `-p robot_protocol:=m20 -p motion_host_ip:=127.0.0.1` and a UDP listener
on 30000; **never point it at `10.21.31.103` with the robot in reach of people**.


### Driving a Lite3 (`robot_protocol: lite3`)

`[system] robot_model: lite3` loads `params/models/lite3.yaml`. The protocol is DEEP Robotics'
high-level UDP commands (the workspace's `docs/lite3_udp_api.md`): 12-byte `SimpleCMD`
(`code, value, type 0`) and 20-byte `ComplexCMD` (`code, 8, type 1, double`), little-endian, to
`motion_host_ip:motion_host_port` (`192.168.1.120:43893`).

| ROS call | Sent to the Lite3 |
|---|---|
| (always) | heartbeat `0x21040001` every 200 ms; navigation mode `0x21010C03` once after the first one |
| `cmd_vel` | velocity commands `0x0140` / `0x0145` / `0x0141` (m/s, m/s, rad/s; clamped to ±1.0 / ±0.5 / ±1.5), re-sent at 20 Hz while younger than `cmd_timeout`, then zero three times |
| `set_motion_key` "0" / "2" | one zero velocity, the stand-sit **toggle** `0x21010202`, navigation mode again. Both keys send the same toggle: the robot's state is not read, so "0" on a standing robot sits it down |
| `set_motion_key` "4" | one zero velocity, the soft emergency stop `0x21020C0E` |
| any other key, `set_policy_mode`, `set_speed_scale` | nothing; `success: false` |
| `set_safety_lock` | nothing sent; the lock is this node's, as on the M20 |

Navigation mode is what makes the robot take velocity commands from this computer; while in it the
remote's sticks do not move the robot (`0x21010C02` is manual mode, not sent here). **Unmeasured:**
`angular.z` is negated as the vendor's `Lite3_ROS` does; check the sign on the robot.

The robot reports its state at 50 Hz to the address in its `~/jy_exe/conf/network.toml`
(`target_port` = `state_port`, 43897); the datagrams are counted on the monitor's telemetry row and
not parsed yet, so a Lite3 publishes no `battery_state`.

Testing without the robot: `-p robot_protocol:=lite3 -p motion_host_ip:=127.0.0.1` and a UDP
listener on 43893 (`struct.unpack('<3i' / '<3id')`). `192.168.1.120` is also the G23 controller's
address.

### What the M20 says of its own health

The receive thread gathers three things out of the robot's reports and publishes them, on each
change, on the latched `driver_status` (`syncai_common/DriverStatus`):

| Field | From |
| --- | --- |
| `motion_state` / `motion_state_name`, `soft_estop` | `BasicStatus.MotionState` (1002/6); `soft_estop` is state 2 |
| `hard_estop` | `BasicStatus.HES` (1002/6) |
| `faults` | the abnormal status report (1002/3), which the robot sends at 2 Hz: each `errorCode` / `component` with the manual's name (1.3.2) and a severity |
| `link_alive` | false once no report has arrived for 3 s; the other fields then keep the last word heard |

A code the manual names a "Warning" is `WARNING`; every other one, a code the manual does not
list included, is `PROTECTION` — but the autonomous charging errors, `0x85xx` (the Autonomous
Charging Manual V1.0.1-0's table: `0x8503` No Location Information, `0x8506` No Current, …),
which are `WARNING`: the robot ends the charge and stands (after `0x8506` on arrival it also
leaves the dock), so a failed docking does not latch `ERROR`. The robot says "no fault" as one entry with `errorCode` 0
(robot01, 2026-12-01), read as an empty list.

This node judges nothing and stops nothing on any of it: `syncai_robot_state` latches `ERROR` on
an emergency stop or a `PROTECTION` fault and shows the code. A soft emergency stop lasts 3 s
before the robot goes idle by itself (manual 1.2.3), so it is one or two samples here. Each
fault is also logged when it appears and when it clears (`[M20] fault 0x8211 (CPU Usage Overload
Protection), component 0x0`).

### The G23's controller

On a G23 the node talks to SyncAI-Device-MotorControl through its text operator port:
commands are lines, and the controller sends `key=value` replies back (`kind=status` on change
and once a second, `kind=state` 20 times a second). The same values also come, 200 times a
second, on the controller's binary sensor stream when it is switched on (below). Navigation-facing behaviour is meant to be what it was with `g2_deploy_rs`; the
differences the node cannot hide are listed here. The controller needs no extra setting.

**One socket.** It is bound to `telemetry_recv_ip:telemetry_recv_port` and not connected: text
replies are taken only from `command_target_ip:command_target_port`, the sensor stream only from
`command_target_ip:stream_handshake_port`, and a datagram from any other address is dropped.
The controller answers whoever sent it a datagram last: with nothing else to say for a second
the node sends one empty line (a single newline), which the controller counts as "someone spoke"
but not as an input.

**The sensor stream (protocol v1.0).** A one-way binary UDP stream, 200 Hz, with the IMU, the
joints, their temperatures and faults, the battery and the controller's state in one datagram
(`g23/stream.rs` has the layout). The controller sends it only when it was started with
`ROBOTDOG_SENSOR_STREAM_TARGET=<telemetry_recv_ip>:<telemetry_recv_port>`, and only while this
node's hello (once a second, to `stream_handshake_port`, default 40040) keeps arriving: it stops
10 s after the last one. While the stream comes, `imu`, `motor_states` and `mode` are published
from it at 200 Hz (`motor_states_low_rate` stays 20 Hz) and the text replies' values are not
published; their status and refusals are still read. 100 ms without a stream datagram and the
text replies are published again, at 20 Hz, with one log line each way. Nothing has to be set on
this node for either case.

A part of a datagram that cannot be trusted (a number that is not finite, a code this node does
not know, a count that does not fit) is skipped alone, with a warning, and the other parts are used. `motor_states` is published
only when the joint positions were read; a skipped velocity, torque, temperature or fault list
beside them reads 0 there. A datagram whose structure is wrong (its
length, a part twice) is dropped whole. Either counts as an error in the monitor's table, and so
does a datagram that others were lost before.

The text replies are read by the same rule: a `kind=state` field that cannot be read (a list of
the wrong length, an item that is not a finite number) is skipped with a warning that names it
and counted in the monitor's table, the other fields are used. `?` and `-` are the controller
saying it does not know a value, not errors: an item reads 0, a battery value is left out.

Two things that look like faults and are not. Each time a stream session starts, its first
datagram has no joint feedback yet, so `No feedback yet from` names all 12 joints once. And while
the stream comes the text replies are still read: a field of theirs that cannot be read is
counted in the monitor's table without a log line, since their values are not published then.

Every datagram carries the protocol version (major, minor) in its bytes 4 and 5. Another major
than this node's is dropped with a warning that names both versions, and the text replies are
used; another minor is read. Whoever changes the layout raises the version on both sides, and
the byte vectors in `g23/tests/stream.rs` with it. A datagram is used only from the session the controller confirmed in its reply to this node's
last hello (the reply echoes the hello's nonce), and only if it is newer than the last one
(`tx_seq`): a restarted controller is followed after the next handshake, within a second.
A datagram without the controller's state (the controller leaves it out when it stopped for a
reason this protocol version has no code for) is not filled in from an older one: `mode`
reports motion 8, motion keys are not sent, and a warning says so. `battery_state` (10 Hz) is
published only from a datagram that carries a battery reading.

**Not together with the controller's web operator.** The two take the replies from each other
(the web operator sends the same empty line once a second even with no page open). Measured with
the previous two-source version of this node while its sensor stream was down: `mode` dropped
from 21 Hz to 11 Hz with the web operator idle and to 3.5 Hz while it sent 10 commands a second,
with the status unknown for seconds at a time. Driving from the web page and from ROS at once is
not supported.

**How a motion key becomes commands.** The old controller did everything in one line. This one
treats each datagram as a new input and drops the previous input's one-shot requests, connects
behaviors only through `stand`, and refuses to walk until the robot has finished standing (about
3 s). So a key sets a goal, and every 50 ms (and on every reply) the commander in `g23/command.rs`
compares the controller's status with it and sends the one line that moves it closer; the rule
table is on `Commander`.

* Key 0: `stand`, then the current policy's `rl_fcn` / `rl_him` every 250 ms until the controller
  lets it in. Key 2 while walking: `stand`, then `rest`. Key 1 only from standing.
* A key that cannot be sent now (the controller is stopped, its status is not known, key 1 when
  not standing) is refused: `set_motion_key` answers `false` with the reason. Key 4 always goes.
* A goal is given up after 8 s, when the controller stops, or when its status is lost, with a
  WARN that carries the controller's last refusal reason.
* cmd_vel is not forwarded during a goal, an emergency stop, an unlock or a controller stop; a
  cmd_vel that stops coming is followed by one zero velocity after 300 ms.
* An emergency stop is sent at once from the calling thread, then every 50 ms until the
  controller reports a stop (at most 1 s). It passes the safety lock and needs no status.
* Without the controller's status (none heard for 2.5 s; it is repeated once a second) `mode`
  reports motion 8 and motion keys are not sent (WARN); an emergency stop and cmd_vel still go
  out, and an unlock sends `reset` once and `resume` once.

**What is different from `g2_deploy_rs`.**

| Interface | Before | Now |
|---|---|---|
| `imu`, `motor_states`, `mode` rate | ~200 Hz | ~20 Hz (the rate of the controller's text replies) |
| a values line too long for one datagram | did not happen | the controller cuts it between fields and each part is read on its own: `imu` is published only from the part with the attitude and `motor_states` only from the part with the positions, **with 0 for any velocity, torque, temperature or fault code that went into another part** (also 0 for angular rate / acceleration). Not seen in simulation (a line is about 700 bytes, the limit about 1500); not measured on the robot |
| `set_motion_key "3"` (damping) | sent | fails, nothing sent: the controller has no damping behavior |
| `set_motion_key "5"` (MPC / LMA) | sent | fails, nothing sent, until the controller has LMA |
| `set_motion_key "4"` (estop) | damping | the controller lies the robot down compliantly |
| `set_policy_mode` while walking | switched in place | the robot stops, stands, then walks with the new policy (a few seconds) |
| `set_policy_mode 4` (IsaacSim) | its own policy | walks with PPO (`rl_fcn`), as any number other than 1 |
| `mode` motion state | 2 while lying down, then 3 for 3 s, then 8 | 8 almost at once (2 may not show at all); no 9 or 10 |
| lateral speed | clamped to 0.4 m/s by the controller | clamped to 0.4 m/s here (the controller would allow 0.6) |
| yaw rate in policy 1 (HIMLoco) | up to 2.5 rad/s | up to 1.0 rad/s (the controller's limit) |
| `MotorState.error` | always 0 | the controller's fault cause for that joint: 1 over temperature, 2 over current, 3 over voltage, 4 under voltage, 5 temperature sensor broken, 6 link timeout, 7 other |
| `battery_state` | every BMS packet; mean of two thermistors; 8 cells | 10 times a second while the controller says the BMS is usable and the reading has a value; the hottest point; no cell list |
| `imu` / `motor_states` precision | raw floats | what the text line prints: rpy, omega, q, dq to 4 decimals, acc to 3, tau to 2 |
| `set_motion_key` 0 / 1 / 2 while the controller is stopped or its status is unknown | sent | answers `success: false` with the reason and nothing is sent; a WARN says the same |
| `telemetry_recv_port` / `command_target_port` | 50010 / 50051 | 40041 / 40020 |
| idle traffic | nothing sent unless commanded | one empty line a second |

**Unlocking (`set_safety_lock false`), in detail.**

* One unlock sends at most one `reset`. `resume` is repeated every 50 ms for up to 1 s.
* After a release the robot is still lying down and waits for key 0: `mode` reports motion 8
  (the console shows it as idle), not a fault.
* If the stop reason changes during an unlock: a `reset` that uncovers an operator stop goes on
  with `resume`, but a `resume` that uncovers a hardware stop sends no `reset`; the WARN a second
  later says the controller is still stopped after `resume`, and the person unlocks again (that
  unlock starts from the hardware stop and sends its one `reset`). Decided 2026-12-03, the same
  as the two-source version of this node.
* The `reset` is a single datagram. If it is lost, or the socket refuses it because the
  controller's port was unreachable a moment before (a connected UDP socket reports that on the
  next send), the unlock does nothing and a WARN follows a second later: ask again.
* An unlock that arrives right after an emergency stop, before the controller's status shows
  the stop (about one status period), finds the controller "running" and sends only a zero velocity, and it
  also ends the emergency stop's repeats. The controller is stopped all the same: unlock again.
* An unlock on a controller that is not stopped sends one zero velocity, as a release always
  has: a cmd_vel from before it does not go on by itself, and the next cmd_vel restores it.

**Expected in the controller's log.** While the robot stands up (about 3 s) this node asks for
the locomotion behavior every 250 ms and the controller refuses each time, logging one WARN per
ask: about 12 lines per stand-up. That is the sequence working, not a fault.

**Known gap: 2.5 s to notice a silent controller.** The status line is only guaranteed once a
second, so the node trusts the last one for 2.5 s. A motion key pressed in that window acts on a
stale status; the controller remains the last gate for what it accepts.

### The G23's velocity scales

The gait controller under-tracks cmd_vel, so each axis is multiplied by its direction's gain
(`scale_*`, `params/models/g23.yaml`) before the `vel` line goes out. The forward and turn
gains were measured on robot01 against `/odom`: yaw from the lidar IMU's gyro (a direct
measurement), forward speed differentiated from the LIO pose (the softer number). Only
steady-state points count, since a bin taken while the command is still ramping measures the
ramp, not the gain. Two navigation runs, each holding one plateau long enough to matter:

| Run | Scale | Command | Measured | Ratio | n |
| --- | --- | --- | --- | --- | --- |
| A | 1.00 | 0.80 m/s | 0.624 | 0.78 | 153 |
| A | 1.00 | 1.30 rad/s | 0.695 | 0.53 | 125 |
| B | 1.15 | 0.60 m/s | 0.495 | 0.82 | 321 |
| B | 1.67 | 0.65 rad/s | 0.776 | 1.19 | 202 |

The shipped values fold run B's residual error back in: 1.15 / 0.82 and 1.67 / 1.19, both landing
on 1.40.

**Known weak.** This is one plateau per axis per run, and the two runs do not agree with each
other: run B reached 0.776 rad/s from a commanded value of 1.09, more output from less input than
run A's 0.695 at 1.30. So the response is not a fixed gain, and an earlier reading of it as "gain
plus a hard ceiling at 0.69" was wrong (that curve was built from ramp transients). Until someone
runs an open-loop sweep (hold each of vx 0.2-0.6 and wz 0.2-1.0 for 3-5 s and record the
plateaus), treat these as a working correction, not a calibration, and keep the nav-side commands
modest (`syncai_controller`'s `controller_server_params.yaml`). Lateral and reverse are 1.0,
unmeasured.

### Sensor status on stdout

The node watches five things and prints them as one table every `monitor_report_period` seconds
(5 s by default), so attaching to the `driver_manager` pane answers "is everything alive?" at a
glance:

```
[Monitor] Sensor status (uptime 00:12:34)
  SENSOR     STATUS        RATE       AGE  DETAIL
  telemetry  OK         19.5 Hz    0.02 s  from 192.168.1.120:40020, parse warnings 0 (total 0)
  command    IDLE        0.0 Hz   12.30 s  sent 1234, failed 0, safety_lock off
  lidar      OK         10.0 Hz    0.05 s  points 19968
  imu        OK        200.0 Hz    0.00 s  received 145210
  camera     STALE       0.0 Hz    3.21 s  last frame 98 KB
```

| Row | Source | Statuses |
| --- | --- | --- |
| `telemetry` | the controller's replies | `NO DATA` (never), `OK`, `STALE` (none for `monitor_telemetry_timeout`) |
| `command` | sends to the controller | `IDLE` (nothing sent for `monitor_command_idle`: normal while nobody drives), `OK`, `ERROR` (a send failed within the last 2 s, e.g. ICMP port unreachable). UDP has no ack, so the controller can never be shown as down from this side |
| `lidar` | `monitor_lidar_topic` (G23: `livox/lidar` CustomMsg; M20: `pointlio/body_cloud` PointCloud2 since 2026-11-27 — Point-LIO's scans, not the vendor's `/LIDAR/POINTS_UDP`, because each subscribing process costs the relay one more ~2.8 MB unicast copy every 0.1 s, so the row also goes `STALE` when Point-LIO stops; `monitor_lidar_type` `livox` / `pointcloud2` picks the message type) | `NO DATA`, `OK`, `STALE` (`monitor_lidar_timeout`) |
| `imu` | `monitor_imu_topic` (`sensor_msgs/Imu`; G23: `livox/imu`, the MID360's; M20: the vendor's `/IMU`) | `NO DATA`, `OK`, `STALE` (`monitor_imu_timeout`). Its own row, not part of `lidar`, because the two stop independently (separate UDP ports on the MID360, separate sources on the M20) |
| `camera` | `image_raw/compressed` from `syncai_camera_feeder` | `NO DATA`, `OK`, `STALE` (`monitor_camera_timeout`) |

Rates are counts over the last 2 s. A change of status is logged the moment it happens (checked
every 0.5 s): `WARN` into `STALE` / `NO DATA` / `ERROR`, `INFO` on recovery; `OK` <-> `IDLE` on the
command row is not logged. The table replaces the old once-a-second `[Telemetry] Received N bytes`
line.

**Why the M20's lidar row is not the lidar's own topic** (robot01, 2026-11-27). The vendor's
`/LIDAR/POINTS_UDP` is ~2.8 MB at 10 Hz (~108 k points), relayed from 10.21.31.106 (ROS 2 Foxy,
asynchronous publishing), and Fast DDS sends one unicast copy per subscribing process: this node
subscribing it only to count messages doubled what the relay sends every 0.1 s. With two
subscribers the cloud arrived ~78 ms after the relay's stamp, 3.7 ms of it the network — latency
Point-LIO's pose, and so the controller, carried. `pointlio/body_cloud` is the same scans after
Point-LIO (~1.2 k points). A lidar that stops alone is warned about by Point-LIO itself
(`lidar_source_timeout`).

Watching the lidar and camera costs a deserialised copy of every message in this process (a ~20k
point CustomMsg at 10 Hz, a JPEG at 30 Hz): rclrs has no serialized subscription to avoid it.

### Threads

| Work | Runs on | C++ equivalent |
| --- | --- | --- |
| `cmd_vel` | its own rclrs Worker | `cmd_vel_cb_group_` |
| The four services | one shared Worker, run one at a time | `services_cb_group_` |
| Receive replies, tick the commander (G23) | its own `std::thread`, outside the executor | same (receive only) |
| M20 send / receive (M20) | two `std::thread`s in `M20Link`: heartbeat + 20 Hz axis command, status | — (Rust-only) |
| M20 battery (M20) | one rclrs Worker of its own: `/BATTERY_DATA` → `battery_state` | — (Rust-only) |
| Lidar / camera subscriptions | one rclrs Worker of their own | — (Rust-only) |
| Status table | its own `std::thread` (`monitor`) | — (Rust-only) |

The cmd_vel and services workers share the robot's driver (`Arc<dyn RobotDriver>`) and the safety
lock, both thread-safe: the driver's methods take `&self` (the G23's gains are ROS parameters, the M20's
newest cmd_vel is behind a mutex), and the lock is an `AtomicBool`. On a G23 the one UDP socket is
read by the telemetry thread (its own handle) and written only through `CommandLink`, a lock
around the commander: cmd_vel, the services and the telemetry thread's 50 ms ticks all go through
it, so datagrams leave in the order they were decided. The commander has no thread of its own:
its repeats and timeouts run on the telemetry thread's ticks, while an intent's first datagram
(an emergency stop included) leaves from the thread that asked.

### Differences from the C++ version

* **The params YAML key is `/**`, not `/**/driver_manager`.** rclrs only matches keys that are
  exactly `/**` or the node's full name (`/<robot_id>/driver_manager`) and **does not expand
  wildcards**; `/**/driver_manager` raises no error, it just silently falls back to the code
  defaults for everything (the velocity gains go back to 1.0).
* **The velocity gains are ROS parameters** and can be changed at runtime; the range is >= 0 and
  negative values are rejected (the C++ version accepts them).
* **`reset_safety` is replaced by `set_safety_lock` (`std_srvs/SetBool`).** It can also engage the
  lock from outside (`true`, no lie-down command sent), not only release it (`false`). While the
  lock is engaged, cmd_vel is dropped as well, not only motion keys other than ESTOP.
* **Releasing (`false`) always asks the G23's controller to clear its own stop**, whether or not
  this node's lock was engaged: the controller stops by itself (emergency stop, a device fault, a
  low battery). `resume` is sent for an operator or battery stop, `reset` for a hardware one, and
  **one unlock sends one `reset`** (each makes the controller re-enable every motor). After it
  the controller waits for a stand command (key 0). `safety_locked` shows this node's lock only;
  the controller's stop shows as motion 3 in `mode`.
* **Failed command sends are logged** (throttled to once a second); the C++ version discards the
  return value of `sendto()`.
* **There is no SIGINT handler.** rclrs does not handle signals, so Ctrl-C / `ros2 launch` shutdown
  terminates the process with the default action and `Drop` does not run (the OS closes the
  sockets). Also, a process backgrounded with `&` from a non-interactive shell script ignores
  SIGINT; stop it with SIGTERM in scripts.

### Testing

```bash
# Inside the container
cd /workspace/src/syncai_driver_manager && cargo test --target-dir /workspace/build/.clippy
```

The unit tests are in a `tests/` directory beside the modules they test (`tests/`, `g23/tests/`,
`m20/tests/`), one file per module, each included at the end of its module with `#[cfg(test)] #[path = "tests/<module>.rs"] mod tests;`, so they can still
test private functions. `g23/protocol.rs`, the commander in `g23/command.rs`, `m20/protocol.rs`, `m20/battery.rs` and
`health.rs` are pure (the G23 reply samples were captured from the real controller), and the rest (the command link, the M20 link, the service logic against a
recording driver) use loopback sockets at most, so no unit test needs a ROS graph or the robot. For end-to-end tests use loopback
(`-p telemetry_recv_ip:=127.0.0.1 -p command_target_ip:=127.0.0.1` plus different ports) and a
separate `ROS_DOMAIN_ID`, and **never send commands to `192.168.1.120`**: that is the real robot's
controller.

## Code highlights

A few notable ways `rclrs` differs from `rclcpp` / `rclpy`:

* **The executor comes before the node.** First `Context::default_from_env()?.create_basic_executor()`,
  then create the node from the executor, and finally `executor.spin(...)`.
* **A Worker is rclrs's callback group.** `node.create_worker::<T>(initial)` creates a worker that
  owns some state, and the subscription / service / timer callbacks it creates receive `&mut T`.
  * Callbacks under the same worker **run one at a time** (like an rclcpp `MutuallyExclusive`
    group), so the payload does not need to be wrapped in `Arc<Mutex<..>>`.
  * Each worker has **its own wait-set thread** and its callbacks run directly on it, so different
    workers run **in parallel**, even with the single-threaded `BasicExecutor`.
  * `node.create_subscription(...)` / `node.create_service(...)` attached directly to the node all
    queue on the executor's single thread and block each other.
* **Message types come from `ros-env`.** `use ros_env::std_msgs::msg::String;`. Message packages
  are not listed under `[dependencies]` in `Cargo.toml`; they are declared in `package.xml` and
  wired in by `colcon-ros-cargo` at build time.

## The shared message package syncai_common

The `msg` / `srv` / `action` definitions are not in this repo but in
[SyncAI-Robot-Interface](https://github.com/chungweeeei/SyncAI-Robot-Interface)
(colcon package name `syncai_common`), shared by the whole syncai stack. As in
`SyncAI-Robot-Backend` and `SyncAI-Robot-Workspace`, it is pulled into the container workspace's
`src/` with [vcstool](https://github.com/dirk-thomas/vcstool) rather than a git submodule.

`postCreateCommand` imports it automatically when the Dev Container is created (skipped if it is
already there). To update it by hand, inside the container:

```bash
cd /workspace
vcs import < src/syncai_driver_manager/interface.repos           # first time, creates src/syncai_common/
vcs import --force < src/syncai_driver_manager/interface.repos   # after changing the version, or to discard local changes
```

Things to know:

* **`vcstool` is in the container; the host does not need it.** The image already has
  `python3-vcstool`.
* **It lives in the workspace volume, not in this repo.** It is another git repo's working tree:
  change messages in that checkout inside the container and commit them there. The next `--force`
  import overwrites anything uncommitted, and deleting the workspace volume deletes it too.
* **It is pinned to the `dev` branch**, consistent with the backend / workspace (`main` lags behind
  `dev`). To change versions, edit `version` in `interface.repos` and commit that one-line diff.

### Using these messages in the node

`syncai_common` is a standard `rosidl` package; during `colcon build` the underlay's
`rosidl_generator_rs` also generates Rust bindings for it (`msg` / `srv` / `action`).
Use it like `std_msgs`: **do not add it to `Cargo.toml`**; add it to the package's `package.xml`:

```xml
<depend>syncai_common</depend>
```

Then in code:

```rust
use ros_env::syncai_common::msg::RobotState;
```

This works through the `ros-env` build script: it scans every
`<prefix>/share/<package>/rust/Cargo.toml` on `AMENT_PREFIX_PATH` and `include!`s every crate marked
`[package.metadata.ros-env] include = true` into the `ros_env` crate; the crate generated for
`syncai_common` carries that marker. The `AMENT_PREFIX_PATH` colcon passes when building a package
only contains **the dependencies that package declared**, so if `package.xml` is missing the
`<depend>`, `ros_env::syncai_common` does not exist.

## The container user

The container runs as `ros` (uid/gid 1000) by default, not root, so even when the bind-mounted repo
is written from inside the container (e.g. by `cargo fmt`) the files do not become root-owned on the
host. `sudo` needs no password when you need to install packages.

The Rust toolchain is installed in `/home/ros/.cargo`, where the cargo registry / git cache volumes
are mounted too.

If your host user's uid is not 1000 (common on Linux; macOS is unaffected), change `USER_UID` /
`USER_GID` under `build.args` in `devcontainer.json` and **Rebuild Container**.

## Switching ROS 2 distro

The default is Humble. The distro name is passed into the Dockerfile from `build.args.ROS_DISTRO`
in `devcontainer.json` and used for apt package names, the `.repos` URL and the setup script;
**Rebuild Container** after changing it. Note that `FROM ros:humble-ros-base` in
`.devcontainer/Dockerfile` is currently hard-coded and has to be changed along with it.

Distros that `ros2_rust` currently ships a `.repos` file for: `humble`, `jazzy`, `kilted`, `lyrical`,
`rolling`.

> Humble runs on Ubuntu 22.04, whose pip does not know `--break-system-packages`; from Jazzy on
> (24.04) it is required instead. The pip step in the Dockerfile already branches on the distro.

## Known limitations

* **Nothing engages the safety lock automatically.** It changes only through `set_safety_lock`,
  and no condition lies the robot down. Two triggers are still to be designed, for both robots:
  * Joint overheat. The reference implementation's joint temperature thresholds: >= 75 °C warn,
    >= 95 °C lie down, >= 115 °C ESTOP. This node publishes the temperatures and acts on none.
  * Low battery. `syncai_robot_state` judges it (`WARNING` below 20 %, cleared above 25 %) but
    only reports, and this node has no service for it to call.

  An earlier `SafetyLock::trigger` (engage, then lie down) had no caller and sent the G23's
  lie-down command directly; it was removed, and a trigger written now should go through `set_motion_key`'s
  path so it works on either robot.
* **The G23's commander has no thread of its own**: the zero velocity 300 ms after cmd_vel stops,
  an emergency stop's repeats and a motion key's next step all run on the telemetry thread's
  ticks. If that thread ended, only what each call sends at once would still go out, and the
  controller's own 500 ms velocity timeout would be what stops the robot.
* All nodes currently run in the same container. If they are split into several containers later,
  they must share a Docker network and the same `ROS_DOMAIN_ID`.
* No GUI (RViz / rqt). Using one needs X11 forwarding set up separately (XQuartz on macOS).

## References

* [ros2_rust](https://github.com/ros2-rust/ros2_rust)
* [rclrs examples](https://github.com/ros2-rust/examples/tree/main/rclrs)
* [rclrs on docs.rs](https://docs.rs/rclrs)
