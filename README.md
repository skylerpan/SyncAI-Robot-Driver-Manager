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

The defaults in `params/driver_manager_params.yaml` are the real robot's addresses (receive on
`192.168.1.103:40041`, send to `192.168.1.120:40020`). Without that NIC the bind fails and the node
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
├── launch/driver_manager.launch.py   # reads robot_id from system.ini as the namespace
├── params/driver_manager_params.yaml # UDP addresses and velocity correction gains
├── src/
│   ├── main.rs
│   └── driver_manager_node/
│       ├── mod.rs          # wiring: parameters → sockets → pub/sub/service → telemetry thread
│       ├── parameters.rs   # velocity gains (dynamically settable), UDP addresses (read-only)
│       ├── protocol.rs     # pure: command lines, the controller's text replies, mode numbers
│       ├── session.rs      # the one UDP socket, a handle each for receiving and sending
│       ├── command.rs      # CommandLink (the only sender, a lock around the commander), commander, safety lock
│       ├── telemetry.rs    # receive replies, publish them as ROS messages, tick the commander
│       ├── health.rs       # pure sensor bookkeeping: rates, statuses, the stdout table
│       ├── monitor.rs      # lidar / camera subscriptions + the status-table thread
│       ├── publishers.rs   # imu / motor_states (+ _low_rate) / battery_state / mode / safety_locked
│       ├── subscriber.rs   # cmd_vel -> vel
│       └── service.rs      # set_motion_key / set_policy_mode / set_speed_scale / set_safety_lock
│
│   # Only for developing this repo on its own; SyncAI-Robot-Workspace does not use these
├── interface.repos         # vcstool list: where the shared syncai_common messages come from
└── .devcontainer/          # Dockerfile + devcontainer.json
    └── livox_msgs/         # messages-only livox_ros_driver2 + import_livox_msgs.sh
```

The workspace inside the container looks like this, matching the paths in SyncAI-Robot-Workspace:

```
/workspace/                     # named volume syncai-ros2-rust_workspace
├── build/ install/ log/ .cargo/
└── src/
    ├── syncai_common/          # shared messages, vcs-imported by postCreateCommand
    ├── livox_ros_driver2/      # messages only, from .devcontainer/livox_msgs (postCreateCommand)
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

The boundary between ROS 2 and the low-level controller (SyncAI-Device-MotorControl): text
commands go out over UDP and the controller's text replies come back on the same socket (see
"Controller: MotorControl" below). It is a Rust port of the C++ (rclcpp)
`syncai_driver_manager` in SyncAI-Robot-Workspace, and **its external interface is deliberately
identical**: the node name `driver_manager`, the executable `driver_manager_node`, parameter names,
topics, message types, QoS and service names are all the same, except for the `safety_locked` topic
(added) and the `set_safety_lock` service (replaces `reset_safety`); see the differences below.
Anything that calls `reset_safety` must switch to `set_safety_lock`. For behavioural details
such as the packet format, the motion key table and where the velocity correction comes from, the
C++ README is authoritative.

| Direction | Interface |
| --- | --- |
| Publishes | `imu` (`syncai_common/IMUState`, SensorData), `motor_states` (`syncai_common/MotorStates`, SensorData), `motor_states_low_rate` (the same messages thinned to 20 Hz, SensorData; what `syncai_robot_state` and the backend subscribe — `motor_states` follows the controller's replies, which are 20 Hz themselves), `battery_state` (`sensor_msgs/BatteryState`, reliable depth 10), `mode` (`std_msgs/Int32MultiArray`, reliable depth 10), `safety_locked` (`std_msgs/Bool`, reliable + transient local depth 1; published at startup and whenever the safety lock changes; **Rust-only addition**, not in the C++ version) |
| Subscribes | `cmd_vel` (`geometry_msgs/Twist`) → `vel vx vy wz`; dropped (nothing sent) while the safety lock is engaged, and held back during a motion-key sequence, a stop and an unlock. For the sensor monitor only (**Rust-only addition**, counted, never used): `livox/lidar` (`livox_ros_driver2/CustomMsg`), `livox/imu` (`sensor_msgs/Imu`), `image_raw/compressed` (`sensor_msgs/CompressedImage`), all best-effort |
| Services | `set_motion_key`, `set_policy_mode`, `set_speed_scale`, `set_safety_lock` (`std_srvs/SetBool`: `true` engages the safety lock without sending any command, `false` releases it **and always asks the controller to clear its own stop** (`reset` or `resume`, by the stop's reason); **replaces the C++ version's `reset_safety`** (`std_srvs/Trigger`), so callers of `reset_safety` must switch) |
| Parameters | `telemetry_recv_ip/port`, `command_target_ip/port` (read-only), `scale_fwd` / `scale_back` / `scale_left` / `scale_right` / `scale_turn_l` / `scale_turn_r` (>= 0, changeable at runtime with `ros2 param set` or `set_speed_scale`; never written back to the YAML), `monitor_report_period` / `monitor_telemetry_timeout` / `monitor_lidar_timeout` / `monitor_camera_timeout` / `monitor_command_idle` (seconds, read-only; see below) |

### Sensor status on stdout

The node watches four things and prints them as one table every `monitor_report_period` seconds
(5 s by default), so attaching to the `driver_manager` pane answers "is everything alive?" at a
glance:

```
[Monitor] Sensor status (uptime 00:12:34)
  SENSOR     STATUS        RATE       AGE  DETAIL
  telemetry  OK         19.5 Hz    0.02 s  from 192.168.1.120:40020, parse warnings 0 (total 0)
  command    IDLE        0.0 Hz   12.30 s  sent 1234, failed 0, safety_lock off
  lidar      OK         10.0 Hz    0.05 s  points 19968, imu OK 200.0 Hz
  camera     STALE       0.0 Hz    3.21 s  last frame 98 KB
```

| Row | Source | Statuses |
| --- | --- | --- |
| `telemetry` | the controller's replies | `NO DATA` (never), `OK`, `STALE` (none for `monitor_telemetry_timeout`) |
| `command` | sends to the controller | `IDLE` (nothing sent for `monitor_command_idle`: normal while nobody drives), `OK`, `ERROR` (a send failed within the last 2 s, e.g. ICMP port unreachable). UDP has no ack, so the controller can never be shown as down from this side |
| `lidar` | `livox/lidar` and `livox/imu` | the worse of the two (they arrive on different UDP ports from the MID360): `NO DATA`, `OK`, `STALE` (`monitor_lidar_timeout`) |
| `camera` | `image_raw/compressed` from `syncai_camera_feeder` | `NO DATA`, `OK`, `STALE` (`monitor_camera_timeout`) |

Rates are counts over the last 2 s. A change of status is logged the moment it happens (checked
every 0.5 s): `WARN` into `STALE` / `NO DATA` / `ERROR`, `INFO` on recovery; `OK` <-> `IDLE` on the
command row is not logged. The table replaces the old once-a-second `[Telemetry] Received N bytes`
line.

Watching the lidar and camera costs a deserialised copy of every message in this process (a ~20k
point CustomMsg at 10 Hz, a JPEG at 30 Hz): rclrs has no serialized subscription to avoid it.

### Threads

| Work | Runs on | C++ equivalent |
| --- | --- | --- |
| `cmd_vel` | its own rclrs Worker | `cmd_vel_cb_group_` |
| The four services | one shared Worker, run one at a time | `services_cb_group_` |
| Receive replies, tick the commander | its own `std::thread`, outside the executor | same (receive only) |
| Lidar / camera subscriptions | one rclrs Worker of their own | — (Rust-only) |
| Status table | its own `std::thread` (`monitor`) | — (Rust-only) |

Everything shared across workers / threads is thread-safe: the gains are ROS parameters, the
safety lock is an `AtomicBool`, and the one UDP socket is read by the telemetry thread (its own
handle) and written only through `CommandLink`, a lock around the commander: cmd_vel, the services and the
telemetry thread's 50 ms ticks all go through it, so datagrams leave in the order they were
decided. The commander has no thread of its own: its repeats and timeouts run on the telemetry
thread's ticks, while an intent's first datagram (an emergency stop included) leaves from the
thread that asked.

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
* **Releasing (`false`) always asks the controller to clear its own stop**, whether or not this
  node's lock was engaged: the controller stops by itself (emergency stop, a device fault, a low
  battery). `resume` is sent for an operator or battery stop, `reset` for a hardware one, and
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

`protocol.rs`, the commander in `command.rs` and `health.rs` are pure, so their unit tests
need neither a ROS environment nor the robot; the reply samples in `protocol.rs` were
captured from the real controller. For end-to-end tests use loopback
(`-p telemetry_recv_ip:=127.0.0.1 -p command_target_ip:=127.0.0.1` plus different ports) and a
separate `ROS_DOMAIN_ID`, and **never send commands to `192.168.1.120`**: that is the real robot's
controller.

## Controller: MotorControl (text replies only)

The node talks to SyncAI-Device-MotorControl through its text operator port and nothing else:
commands are lines, and everything the node knows about the controller comes from the
`key=value` replies it sends back (`kind=status` on change and once a second, `kind=state` 20
times a second). Navigation-facing behaviour is meant to be what it was with `g2_deploy_rs`; the
differences the node cannot hide are listed here. The controller needs no extra setting.

**One socket.** It is bound to `telemetry_recv_ip:telemetry_recv_port` and connected to
`command_target_ip:command_target_port`, so the kernel delivers nothing from any other address.
The controller answers whoever sent it a datagram last: with nothing else to say for a second
the node sends one empty line (a single newline), which the controller counts as "someone spoke"
but not as an input.

**Not together with the controller's web operator.** The two take the replies from each other
(the web operator sends the same empty line once a second even with no page open). Measured with
the previous two-source version of this node while its sensor stream was down: `mode` dropped
from 21 Hz to 11 Hz with the web operator idle and to 3.5 Hz while it sent 10 commands a second,
with the status unknown for seconds at a time. Driving from the web page and from ROS at once is
not supported.

**How a motion key becomes commands.** The old controller did everything in one line. This one
treats each datagram as a new input and drops the previous input's one-shot requests, connects
behaviors only through `stand`, and refuses to walk until the robot has finished standing (about
3 s). So a key sets a goal, and every 50 ms (and on every reply) the commander in `command.rs`
compares the controller's status with it and sends the one line that moves it closer; the rule
table is on `Commander`.

* Key 0: `stand`, then the current policy's `rl_fcn` / `rl_him` every 250 ms until the controller
  lets it in. Key 2 while walking: `stand`, then `rest`. Key 1 only from standing.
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
| `battery_state` | every BMS packet; mean of two thermistors; 8 cells | once a second while the controller says the BMS is usable; the hottest point; no cell list |
| `imu` / `motor_states` precision | raw floats | what the text line prints: rpy, omega, q, dq to 4 decimals, acc to 3, tau to 2 |
| `set_motion_key` 0 / 1 / 2 while the controller is stopped or its status is unknown | sent | answers `success: true` as before, but nothing is sent; a WARN says why |
| `telemetry_recv_port` / `command_target_port` | 50010 / 50051 | 40041 / 40020 |
| idle traffic | nothing sent unless commanded | one empty line a second |

**Unlocking (`set_safety_lock false`), in detail.**

* One unlock sends at most one `reset`. `resume` is repeated every 50 ms for up to 1 s.
* If the stop reason changes during an unlock: a `reset` that uncovers an operator stop goes on
  with `resume`, but a `resume` that uncovers a hardware stop sends no `reset`; the WARN a second
  later says the controller is still stopped after `resume`, and the person unlocks again (that
  unlock starts from the hardware stop and sends its one `reset`). Decided 2026-12-03, the same
  as the two-source version of this node.
* The `reset` is a single datagram. If it is lost, or the socket refuses it because the
  controller's port was unreachable a moment before (a connected UDP socket reports that on the
  next send), the unlock does nothing and a WARN follows a second later: ask again.
* An unlock that arrives right after an emergency stop, before the controller's status shows
  the stop (about one status period), finds the controller "running" and sends nothing, and it
  also ends the emergency stop's repeats. The controller is stopped all the same: unlock again.
* An unlock forgets a cmd_vel that was being forwarded without sending its zero; if cmd_vel
  stops at that very moment the controller's own 500 ms timeout ends it instead of this node's
  300 ms.

**Expected in the controller's log.** While the robot stands up (about 3 s) this node asks for
the locomotion behavior every 250 ms and the controller refuses each time, logging one WARN per
ask: about 12 lines per stand-up. That is the sequence working, not a fault.

**Known gap: 2.5 s to notice a silent controller.** The status line is only guaranteed once a
second, so the node trusts the last one for 2.5 s. A motion key pressed in that window acts on a
stale status; the controller remains the last gate for what it accepts.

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

* All nodes currently run in the same container. If they are split into several containers later,
  they must share a Docker network and the same `ROS_DOMAIN_ID`.
* No GUI (RViz / rqt). Using one needs X11 forwarding set up separately (XQuartz on macOS).

## References

* [ros2_rust](https://github.com/ros2-rust/ros2_rust)
* [rclrs examples](https://github.com/ros2-rust/examples/tree/main/rclrs)
* [rclrs on docs.rs](https://docs.rs/rclrs)
