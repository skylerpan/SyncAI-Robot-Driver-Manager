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
`192.168.1.103:40041`, send to `192.168.1.120:40020`, stream handshake with port 40040). Without that NIC the bind fails and the node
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
│       ├── mod.rs          # wiring: parameters → sockets → pub/sub/service → telemetry and commander threads
│       ├── parameters.rs   # velocity gains (dynamically settable), UDP addresses (read-only)
│       ├── protocol.rs     # pure: command lines out, decoded frame -> message values in
│       ├── protocol_stream.rs # pure: the binary sensor stream and its handshake, decoded
│       ├── protocol_text.rs # pure: the controller's text replies, parsed (used while the stream is down)
│       ├── session.rs      # UDP sockets
│       ├── command.rs      # the queue to the commander, the remembered policy, safety lock
│       ├── commander.rs    # the only sender: state machine that turns intents into datagrams
│       ├── background.rs   # a thread that stops and joins when its handle drops
│       ├── telemetry.rs    # receive the sensor stream (or, without it, the text replies), handshake, publish ROS messages
│       ├── health.rs       # pure sensor bookkeeping: rates, statuses, the stdout table
│       ├── monitor.rs      # lidar / camera subscriptions + the status-table thread
│       ├── publishers.rs   # imu / motor_states (+ _low_rate) / battery_state / mode / safety_locked
│       ├── subscriber.rs   # cmd_vel -> velocity intent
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

The boundary between ROS 2 and the low-level controller, SyncAI-Device-MotorControl
(`robotdog_control`): text command lines go out over UDP and a binary sensor stream comes in over
UDP. (It used to talk to `g2_deploy_rs`, in ASCII both ways; see "Controller: MotorControl" below
for what that changed.) It is a Rust port of the C++ (rclcpp)
`syncai_driver_manager` in SyncAI-Robot-Workspace, and **its external interface is deliberately
identical**: the node name `driver_manager`, the executable `driver_manager_node`, parameter names,
topics, message types, QoS and service names are all the same, except for the `safety_locked` topic
(added) and the `set_safety_lock` service (replaces `reset_safety`); see the differences below.
Anything that calls `reset_safety` must switch to `set_safety_lock`. For behavioural details
such as the packet format, the motion key table and where the velocity correction comes from, the
C++ README is authoritative.

| Direction | Interface |
| --- | --- |
| Publishes | `imu` (`syncai_common/IMUState`, SensorData), `motor_states` (`syncai_common/MotorStates`, SensorData), `motor_states_low_rate` (the same messages thinned to 20 Hz, SensorData; what `syncai_robot_state` and the backend subscribe — `motor_states` stays at the telemetry rate, ~200 Hz), `battery_state` (`sensor_msgs/BatteryState`, reliable depth 10), `mode` (`std_msgs/Int32MultiArray`, reliable depth 10), `safety_locked` (`std_msgs/Bool`, reliable + transient local depth 1; published at startup and whenever the safety lock changes; **Rust-only addition**, not in the C++ version) |
| Subscribes | `cmd_vel` (`geometry_msgs/Twist`) → `vel vx vy wz` (lateral speed limited to ±0.4 m/s; one zero velocity is sent 300 ms after the last cmd_vel); dropped (nothing sent) while the safety lock is engaged. For the sensor monitor only (**Rust-only addition**, counted, never used): `livox/lidar` (`livox_ros_driver2/CustomMsg`), `livox/imu` (`sensor_msgs/Imu`), `image_raw/compressed` (`sensor_msgs/CompressedImage`), all best-effort |
| Services | `set_motion_key`, `set_policy_mode`, `set_speed_scale`, `set_safety_lock` (`std_srvs/SetBool`: `true` engages the safety lock without sending any command, `false` releases it **and always clears the controller's own stop** (`reset` or `resume`, depending on why it stopped); **replaces the C++ version's `reset_safety`** (`std_srvs/Trigger`), so callers of `reset_safety` must switch) |
| Parameters | `telemetry_recv_ip/port`, `command_target_ip/port` (read-only), `scale_fwd` / `scale_back` / `scale_left` / `scale_right` / `scale_turn_l` / `scale_turn_r` (>= 0, changeable at runtime with `ros2 param set` or `set_speed_scale`; never written back to the YAML), `monitor_report_period` / `monitor_telemetry_timeout` / `monitor_lidar_timeout` / `monitor_camera_timeout` / `monitor_command_idle` (seconds, read-only; see below) |

### Sensor status on stdout

The node watches four things and prints them as one table every `monitor_report_period` seconds
(5 s by default), so attaching to the `driver_manager` pane answers "is everything alive?" at a
glance:

```
[Monitor] Sensor status (uptime 00:12:34)
  SENSOR     STATUS        RATE       AGE  DETAIL
  telemetry  OK         19.5 Hz    0.02 s  from 192.168.1.120:50051, parse warnings 0 (total 0)
  command    IDLE        0.0 Hz   12.30 s  sent 1234, failed 0, safety_lock off
  lidar      OK         10.0 Hz    0.05 s  points 19968, imu OK 200.0 Hz
  camera     STALE       0.0 Hz    3.21 s  last frame 98 KB
```

| Row | Source | Statuses |
| --- | --- | --- |
| `telemetry` | datagrams on the telemetry socket, or the controller's text replies while the stream is down (the detail then says `TEXT REPLIES (sensor stream down, 20 Hz)`) | `NO DATA` (never), `OK`, `STALE` (none for `monitor_telemetry_timeout`) |
| `command` | sends on the command socket | `IDLE` (nothing sent for `monitor_command_idle`: normal while nobody drives), `OK`, `ERROR` (a send failed within the last 2 s, e.g. ICMP port unreachable). UDP has no ack, so the controller can never be shown as down from this side |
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
| Telemetry receive | its own `std::thread`, outside the executor | same |
| Lidar / camera subscriptions | one rclrs Worker of their own | — (Rust-only) |
| Status table | its own `std::thread` (`monitor`) | — (Rust-only) |

Everything shared across workers / threads (velocity gains, the safety lock, the command socket) is
thread-safe: the gains are ROS parameters, the safety lock is an `AtomicBool`, and the socket is an
`Arc<UdpSocket>`.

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
* **Releasing (`false`) always clears the controller's own stop**, whether or not this node's
  lock was engaged. The controller stops by itself on an emergency stop (key 4), a device fault
  or a low battery, and stays lying until told otherwise. This node reads why it stopped from the
  stream and sends what clears that reason: `resume` for an operator or battery stop, `reset`
  for a hardware one (followed by `resume` if a stop is left). A stop that cannot be cleared
  (the controller is shutting down or its decision loop stalled) is logged with its code; the
  service still answers success, as it always did. Afterwards the controller waits for a stand
  command (key 0); it does not stand up by itself. `safety_locked` still shows this node's lock
  only; the controller's stop shows as motion state 3 in `mode`.
* **One release sends one `reset`.** Every `reset` makes the controller clear and re-enable all
  the motors and restart its safety timers, and it does not report on the wire whether it refused
  one, so this node does not repeat it: it sends one datagram and then watches the stop reason
  for a second (a `resume` still follows if that is what is left, and a stop that stays is logged
  with its code). If that datagram is lost, or the fault is still there, the release does
  nothing: call `set_safety_lock(false)` again, as with the old controller. `resume` moves no
  motor and is still repeated until the stop is gone, for at most a second.
* **A release the controller refused still looks released from outside.** `set_safety_lock`
  answers success and `safety_locked` goes false, because both describe this node's own lock;
  anything that only reads `safety_locked` (the web console's stop indicator does) shows the
  robot as released while the controller is still stopped. What tells the truth is `mode`
  (motion state stays 3), a stand key that does nothing, and this node's
  `still stopped after reset (stop code N)` warning. Known and left as is for now.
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

The `protocol*.rs` files and `health.rs` are pure functions, so their unit tests need neither a ROS
environment nor the robot. For end-to-end tests use loopback
(`-p telemetry_recv_ip:=127.0.0.1 -p command_target_ip:=127.0.0.1` plus different ports) and a
separate `ROS_DOMAIN_ID`, and **never send commands to `192.168.1.120`**: that is the real robot's
controller.


## Controller: MotorControl

The node talks to SyncAI-Device-MotorControl. Navigation-facing behaviour is meant to be what it
was with `g2_deploy_rs`; the differences the node cannot hide are listed here.

**Starting it.** On the controller, besides its usual settings:
`ROBOTDOG_SENSOR_STREAM_TARGET=<this node's telemetry_recv_ip>:<telemetry_recv_port>`. The node
sends a handshake to `stream_handshake_port` once a second; the controller stops the stream 10 s
after the last one. Without that setting (or with a controller too old to have the stream) the
node falls back to the controller's text replies, described next.

**Two sources for the controller's state.** The node always knows which one it is using, logs
every change (`[Telemetry] Controller data source Stream -> Text: ...`, at most once a second)
and shows it in the monitor's table.

| | Sensor stream | Text replies | Neither |
|---|---|---|---|
| Used when | a stream datagram arrived within 100 ms | no stream, and the controller's status and request lines both arrived within 2.5 s and after the last stream datagram | otherwise |
| `imu`, `motor_states`, `mode` | 200 Hz | 20 Hz | not published |
| `motor_states_low_rate` / `battery_state` | 20 Hz / 10 Hz | 20 Hz / 10 Hz | not published |
| Stand → walk, key 1, policy change, unlock by reason | work | work | not attempted (WARN); estop and cmd_vel still go out |
| Motor driver temperature, fault detail, per-pack battery values | in the stream | not in the text line (this node publishes none of them anyway) | |

The text replies are the controller's ordinary operator protocol: it answers whoever sent it a
datagram last. This node becomes that sender whenever it sends a command; when it has nothing to
send and hears no reply for a second, it sends one empty line (a datagram of a single newline),
which the controller counts as "someone spoke" but not as an input: it changes no velocity, no
request and no stop. **If the controller's web operator is running at the same time while the
stream is down**, the two take the replies from each other (the web operator sends the same
empty line once a second even with no page open). Measured on loopback against the controller's
fake backend, 2026-12-01:

| | `imu` | `mode` | State unknown |
|---|---|---|---|
| this node alone | 19 Hz | 21 Hz | never |
| web operator running, nobody driving | 14 Hz | 11 Hz | never; key 0 still ends in walking |
| web operator sending 10 commands a second | under 1 Hz | 3.5 Hz | twice in 40 s, a fraction of a second to a few seconds each; sequences are slow |

So driving from the web page and from ROS at once is not supported without the stream. With the
stream up neither affects the other. Timestamps (`header.stamp`) are the time of receipt in both cases.

**What is different.**

| Interface | Before | Now |
|---|---|---|
| `set_motion_key "3"` (damping) | sent | fails, nothing sent: the controller has no damping behavior |
| `set_motion_key "5"` (MPC / LMA) | sent | fails, nothing sent, until the controller has LMA |
| `set_motion_key "4"` (estop) | damping | the controller lies the robot down compliantly |
| `set_policy_mode` while walking | switched in place | the robot stops, stands, then walks with the new policy (a few seconds) |
| `set_policy_mode 4` (IsaacSim) | its own policy | walks with PPO (`rl_fcn`), as any number other than 1 |
| `mode` motion state | 2 while lying down, then 3 for 3 s, then 8 | 8 almost at once (2 may not show at all); no 9 or 10 |
| `mode` after releasing a stop | up to 3 s of 3, then 8 | 8 at once |
| yaw rate in policy 1 (HIMLoco) | up to 2.5 rad/s | up to 1.0 rad/s (the controller's limit) |
| `MotorState.error` | always 0 | the controller's fault cause for that joint: 1 over temperature, 2 over current, 3 over voltage, 4 under voltage, 5 temperature sensor broken, 6 link timeout, 7 other |
| a joint with no feedback yet | (did not exist) | q / dq / tau_est / temperature / error all 0, and a WARN naming it |
| `battery_state.temperature` | mean of two thermistors | the hottest point |
| `battery_state.cell_voltage` | 8 cells | empty: the controller reports only the lowest cell |
| `telemetry_recv_port` / `command_target_port` | 50010 / 50051 | 40041 / 40020, plus `stream_handshake_port` 40040 |

**What the node does to keep the rest the same.**

* Key 0 sends `stand`, then keeps asking for the current policy's locomotion behavior until the
  controller lets it in (it refuses until the robot has finished standing, about 3 s). The whole
  sequence is given up after 8 s, with a WARN.
* Key 2 while walking sends `stand`, then `rest`: the controller only connects behaviors through
  `stand`.
* Key 1 is sent only when the controller is standing, as before it had no effect while lying.
* cmd_vel is held at zero during those sequences, during an emergency stop and while a stop is
  being cleared.
* `mode`'s policy number is the last `set_policy_mode` value (0 until one is set).
* When the data carries no state this node understands, `mode` reports motion 8; when neither
  the stream nor the text replies are heard, nothing is published. In both cases nothing that
  depends on the state is attempted (a WARN says so), and an emergency stop and cmd_vel still
  go out.

**Expected in the controller's log.** While the robot stands up (about 3 s) this node asks for
the locomotion behavior every 250 ms and the controller refuses each time, logging one WARN
("切換請求：拒絕 … 等它跑完再切") per ask: about 12 lines per stand-up. That is the sequence
working, not a fault.

**The telemetry port trusts the local network.** Datagrams are not checked against the
controller's address; a data datagram is used only if it carries the session the controller
confirmed in a handshake reply (a 64-bit number) and is newer than the last one. The old ASCII
protocol had no source check either.

**While this node sends cmd_vel**, the controller's web operator page updates about once a
second instead of 20 times: the controller answers whoever spoke last.

**The text replies are only read from the controller's address.** The command socket is
connected to `command_target_ip:command_target_port`, so the kernel delivers nothing from
anywhere else to it.

**The wire format** of the stream is written out at the top of
`src/driver_manager_node/protocol_stream.rs`, which is this repo's own decoder. The contract with
the controller is those bytes, the version numbers in every datagram and the evolution rules, not
shared source: the controller (SyncAI-Device-MotorControl, `crates/protocols/sensor_stream`) has
its own implementation and this repo builds without seeing it. The two are held together by the
fixed byte vectors in that file's tests (`*_vector`), which the controller's tests pin its
encoder to as well. A format change bumps the version and changes those vectors on both sides; a
datagram with another major version is refused and logged, a newer minor is read (unknown TLVs
and appended bytes are skipped).

**A command is dropped, not delayed, if the send buffer is full.** Telemetry reads the replies
from a second handle to the command socket and sets it non-blocking; both handles are one socket,
so the commander's sends do not wait either. A UDP send only waits when the send buffer is full,
and then the datagram is lost with a `[Command] send ... failed` warning; a request and an
estop are repeated until the controller shows it took them, and `cmd_vel` keeps arriving.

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
