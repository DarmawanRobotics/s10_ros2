<div align="center">

# s10_ros2

**ROS 2 Jazzy packages for the DEEP Robotics Lynx S10 wheel-legged quadruped: a driver over the
robot's TCP/TLS JSON protocol for speed commands, odometry, IMU, joints, battery, charging and
the stand, sit, gait and emergency-stop commands, a URDF with the documented sensor frames, and
one bringup launch.**

[![CI](https://github.com/DarmawanRobotics/s10_ros2/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/s10_ros2/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/24.04/)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Robot](https://img.shields.io/badge/robot-DEEP%20Robotics%20Lynx%20S10-1F9E93)
[![Dharma](https://img.shields.io/badge/runs-Dharma-4FD1C5)](https://github.com/DarmawanRobotics/Dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Features](#features) · [System](#system) · [Install](#install) · [Usage](#usage) ·
[Interfaces](#interfaces) · [Dharma](#dharma) · [Safety](#safety) ·
[Verify on the robot](#verify-on-the-robot) · [Develop](#develop)

</div>

---

The packages follow the Dharma robot driver contract v1: an application stack such as
[Dharma](https://github.com/DarmawanRobotics/Dharma) drives the S10 exactly as it drives any other
robot, through `cmd_vel`, `odom`, `imu`, `battery`, `diagnostics`, `charge_state` and one
`std_srvs/Trigger` service per robot command. The vendor's navigation, remote and app are not
used: the robot's motion host runs locomotion (and the vendor's auto-charge), the robot's user
computer runs this driver and Dharma.

Written from DEEP Robotics' Software Development Guide V1.0.3-0 and Hardware Development Manual
V1.0.3-0 of the Lynx S10, without a robot at hand: everything only the robot can confirm is in
[Verify on the robot](#verify-on-the-robot).

## Features

**Driver** (`s10_driver`)
- Talks the robot's "Inspection Communication Protocol" to the motion host: 16-byte frames
  (`EB 91 EB 90`, length, message ID, JSON), JSON `PatrolDevice` messages, over TLS (port
  30003, OpenSSL; the robot's self-signed certificate checked or not) or plain TCP once DEEP
  Robotics support turned the encryption off.
- Heartbeat at 2 Hz; the robot's status reports (basic 2 Hz, motion 10 Hz, device 2 Hz,
  abnormal 2 Hz) become `odom`, `joint_states`, `battery`, `charge_state` and `diagnostics`.
  `/IMU` is republished as `imu` in `imu_link`.
- `cmd_vel` → the protocol's velocity command (`0x00110002`, real units, Navigation Mode),
  clamped to the guide's ranges (±1.67 m/s, ±0.4 m/s, ±1.0 rad/s); zero after `cmd_timeout`.
  Sent at `control_frequency`, or each command on receipt with `send_on_command` (off until the
  robot's rate is verified). Optionally the robot's `/NAV_CMD` topic at 10 Hz instead
  (`drdds/msg/NavCmd`, a build option).
- `stand_up` does every vendor step (Navigation usage mode, stand unless already standing, flat
  navigation gait `0x3002`); `sit_down`, `emergency_stop` (soft stop), `control_right`, `dock`
  and `undock` (the vendor's auto-charge), `flat_gait` and `stairs_gait`. `dock` clears the
  vendor's task in error once (`Charge` 2, then `Charge` 1 again).
- Without control, a drive command takes it while the robot stands (Navigation usage mode and a
  navigation gait): a robot stood up by the vendor remote or another tool drives as well.
- Hands off during the vendor's auto-charge: from `dock` until the robot reports idle again and
  `charge_settle_sec` after, no `cmd_vel` (no zero either), no take of control, no stand, sit,
  gait or usage mode call; `emergency_stop` and `undock` pass.
- Starts without the robot, reconnects by itself (no velocity on a new connection before its
  first basic status), sends zero and closes on shutdown (nothing after that zero).
- The protocol (framing, JSON, state, TLS transport, client, velocity and odometry logic) is a
  ROS-free C++ library (`deep_protocol`) with gtests: frames, the guide's JSON, and a fake robot
  over TCP and TLS; the node itself is tested against the fake robot too.

**Description** (`s10_description`)
- xacro URDF: DEEP Robotics' body, 16 joints (HipX, HipY, Knee, Wheel per leg) and meshes from
  [deep_robotics_model](https://github.com/DeepRoboticsLab/deep_robotics_model) (BSD 3-Clause),
  with the IMU, LiDAR and camera frames at the positions of the Hardware Development Manual.

**Bringup** (`s10_bringup`)
- One launch: the driver and `robot_state_publisher`. The LiDAR and IMU are the robot's own
  topics (`/LIDAR/POINTS`, `/IMU`); no sensor driver is started here.

## System

| Part | Address |
|---|---|
| Motion host (AOS), robotserver: the protocol server | `10.21.33.103` (ETH1 `10.21.32.103`); TLS (TCP) `30003`, DTLS (UDP) `30004` |
| Navigation host (NOS), S10 Pro only: the vendor navigation, turned off | `10.21.33.106` (ETH1 `10.21.31.106`) |
| User computer: these packages and Dharma | inside the robot on `10.21.33.0/24` (on the S10 Pro the NOS, `10.21.33.106`, its vendor navigation off); Ubuntu 24.04, ROS 2 Jazzy |
| Front LiDAR | `10.21.33.201`; rear LiDAR `10.21.33.202` (S10 Pro); merged into `/LIDAR/POINTS` by the robot |
| DCU | `10.21.32.121` |
| Wi-Fi | `10.21.41.1/24` |

The driver needs the motion host's protocol port only. `/IMU` and `/LIDAR/POINTS` are the
robot's ROS 2 topics; the guide says `/LIDAR/POINTS` is sent only on the robot's own hosts
(external access through DEEP Robotics support).

## Packages

| Package | Holds |
|---|---|
| [`s10_driver`](s10_driver) | `s10_driver_node`, the `deep_protocol` library and its tests, `config/s10_driver.yaml` |
| [`s10_description`](s10_description) | xacro URDF (DEEP Robotics' body and meshes, the sensor frames), RViz view |
| [`s10_bringup`](s10_bringup) | `bringup.launch.py`: driver + `robot_state_publisher` |
| [`drdds`](drdds) | optional: the robot's `drdds/msg/NavCmd` (and its parts) as the guide prints them, for `velocity_via: topic` |

`include/deep_protocol`, `src/deep_protocol`, `src/driver_node.cpp` and `test/` of the driver
are shared with [m20s_ros2](https://github.com/DarmawanRobotics/m20s_ros2) (Lynx M20 S): the
same files in both repositories, the model picked by the `model` parameter. Change both.

## Install

On the robot's user computer: Ubuntu 24.04 with ROS 2 Jazzy. Work as the normal user: the guide
warns that `su` makes the robot's topics invisible.

```bash
sudo apt install libssl-dev nlohmann-json3-dev ros-jazzy-xacro ros-jazzy-robot-state-publisher
mkdir -p ~/vendor_ws/src && cd ~/vendor_ws/src
git clone https://github.com/DarmawanRobotics/s10_ros2.git
cd .. && source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to s10_bringup
```

`drdds` builds only for `velocity_via: topic`:

```bash
DEEP_WITH_DRDDS=1 colcon build --packages-up-to s10_bringup --cmake-args -DWITH_DRDDS=ON
```

Where the robot already has DEEP Robotics' own `drdds` installed, use that one and leave this
package out (`--packages-skip drdds`): two `drdds` in one environment shadow each other. The
same holds with s10_ros2 and m20s_ros2 in one workspace: colcon refuses two packages of one
name, so put a `COLCON_IGNORE` file into one repository's `drdds`.

## Usage

```bash
source ~/vendor_ws/install/setup.bash
ros2 launch s10_bringup bringup.launch.py                       # namespace s10, TLS
ros2 launch s10_bringup bringup.launch.py transport:=tcp        # encryption turned off
ros2 launch s10_driver s10_driver.launch.py namespace:=s10      # the driver only
ros2 launch s10_description display.launch.py                   # the URDF in RViz, no robot
```

Try it in an open area, a hand on the remote's emergency stop:

```bash
ros2 service call /s10/stand_up std_srvs/srv/Trigger
ros2 topic pub -r 10 /s10/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"   # Ctrl-C: stops
ros2 service call /s10/sit_down std_srvs/srv/Trigger
```

| `bringup.launch.py` argument | Default | |
|---|---|---|
| `namespace` | `s10` | the driver's topics and services, and `robot_state_publisher` |
| `robot_ip` | `10.21.33.103` | motion host |
| `transport` | `tls` | `tls` or `tcp` |
| `params_file` | `s10_driver/config/s10_driver.yaml` | driver parameters |
| `use_driver`, `use_description` | `true` | start the driver, `robot_state_publisher` |
| `xacro_args` | | e.g. `imu_rpy:="1.57 1.57 0"` |

## Interfaces

**Dharma robot driver contract v1.** Relative to the namespace (default `s10`):

| Name | Type | Notes |
|---|---|---|
| `cmd_vel` (sub) | `geometry_msgs/Twist` | body frame; KeepLast(1), reliable; clamped to `max_vx`, `max_vy`, `max_wz`; sent at `control_frequency`, or on receipt with `send_on_command` (see Sending cmd_vel); zero after `cmd_timeout`, then nothing; ignored while control is not held (then a drive command takes control if the robot stands, see Control), and during the vendor's charge task (see Charging) |
| `odom` | `nav_msgs/Odometry` | 50 Hz; `odom` → `base_link`; twist from the motion report, pose integrated (heading from the IMU); covariances set; no TF unless `publish_tf` |
| `imu` | `sensor_msgs/Imu` | `/IMU` (200 Hz) republished in `imu_link` |
| `battery` | `sensor_msgs/BatteryState` | 1 Hz; voltage, percentage, temperature; CHARGING while charging (on the dock or by cable); `present` false without the link |
| `joint_states` | `sensor_msgs/JointState` | 10 Hz, the 16 joint angles, names as in the URDF |
| `height` | `std_msgs/Float32` | 10 Hz, m: the height the body stands at (MotionStatus `Height`, base_link above the floor; 0.29-0.39 seen on the S10 Pro); none while the report gives no height. Dharma's `lidar_sector_node` takes its floor from it (`floor_height_topic`) |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz, status `s10/driver`: `connected`, `control`, `mode`, `faults`, `model`, `firmware` (and `transport`, `velocity_via`, `charge`, `messages_received`); WARN `control not held: <why>` during the vendor's charge task (ERROR `fault: <faults>; control not held: <why>` while the robot lists a fault) |
| `charge_state` | `std_msgs/String` | latched; `idle`, `docking`, `charging` (on the dock only), `line_charging` (by cable), `undocking`, `error` (also on the dock without current) |
| `stand_up` (srv) | `std_srvs/Trigger` | Navigation usage mode, stand (RL control follows by itself; skipped when already standing, where the robot does not answer it), flat navigation gait |
| `sit_down` (srv) | | zero, then sit |
| `emergency_stop` (srv) | | zero, then the soft emergency stop (MotionParam `-2`); always accepted; without the link `success: false`: use the hardware stop; then no drive command takes control until `stand_up` or `control_right` |
| `control_right` (srv) | | the protocol has no control arbitration: sets the Navigation usage mode, message `no arbitration ...` |
| `dock`, `undock` (srv) | | the vendor's auto-charge: `dock` starts it (`Charge` 1) only while the robot reports idle in a basic status from after the call, else answers why (the task, its `0x94xx` faults); a task in error it clears once (`Charge` 2, then `Charge` 1 again), not after an `emergency_stop`; `undock` stops it (`Charge` 0), always accepted. See Charging |
| `flat_gait`, `stairs_gait` (srv) | | gaits `0x3002`, `0x3003`; refused while the robot moves (the guide: switch only when stopped, and before the stairs) |

`stand_up`, `sit_down`, `control_right` and the gaits refuse during the vendor's charge task, with
the reason (see Charging).

**Control.** The velocity command works only in the robot's Navigation usage mode, so the driver
holds control while it has the link and the robot reports Navigation Mode, outside the vendor's
charge task (Charging below: that task sets Navigation Mode too). `stand_up` and `control_right`
set it, and so does a drive command (below). Without control `cmd_vel` is dropped, `diagnostics`
is WARN, and the gait services refuse. A vendor remote or app that switches the mode takes
control away.

**Taking control on a drive command** (`take_control_on_cmd_vel`, on by default). A robot stood up
by the vendor remote or another tool stands in RL control in the regular usage mode. Without
control, a `cmd_vel` above 0.1 m/s or rad/s on one axis (never a stick at rest or noise) takes
control when all of these hold: the link, with a basic status and a motion report received on this
connection, after the last `stand_up`, `sit_down`, `emergency_stop`, `control_right`, `dock` or
`undock` (none while one runs), and a motion report within 0.5 s; a standing state (stand or RL
control: never after a soft emergency stop, nor sitting, idle or damping, which need `stand_up`); no
hardware emergency stop; the robot stopped (measured at most 0.05 m/s and rad/s, so no other
controller drives it); no stand, sit, gait or dock call running; no `emergency_stop` since the last
successful `stand_up` or `control_right`; no failed take within `take_control_retry_sec`; no charge
task of the vendor (none from `dock` until `charge_settle_sec` after the robot reports idle again,
see Charging). The driver then sets the Navigation usage mode, checks the robot's state again and,
when the robot has no navigation gait, sets flat navigation `0x3002` (stair navigation `0x3003` from
the regular stair gait), off the `cmd_vel` callback. That command and the ones during the take are
dropped (about 2 to 4 s: the robot answers each request in 1 to 2 s); the next ones drive once the
robot reports Navigation Mode, so the stick stays pushed. A take that fails or stops after its usage
mode request does not give control, even in Navigation Mode: `cmd_vel` stays dropped (`diagnostics`
WARN, `taking control did not finish`) until a later take finishes (a drive command after
`take_control_retry_sec`, by the same rules) or `stand_up` / `control_right` succeeds. An
`emergency_stop` or the vendor's charge task during a take stops it before its next request. The log
says why a command is ignored (`cmd_vel ignored: not standing (sit): stand_up first`), why a take
failed and, once per take, what it set.

**Sending cmd_vel.** By default the control timer sends at `control_frequency` (20 Hz): the
latest command, zeros for `zero_hold` once no command came for `cmd_timeout`, then nothing; a
command waits for the next tick, up to one period (50 ms). With `send_on_command: true` (the
protocol path) a command leaves on receipt, in the `cmd_vel` callback, after the checks of the
tick (control held, no unfinished take, nothing during the vendor's charge task): at once while
the robot's rate allows it, and always when it is the zero that stops a motion; else it is held
and the timer, at 100 Hz in this mode, sends the latest command once the rate allows it. The rate
is a token bucket: a command sent takes a token, one comes back every `min_send_gap` (0.02 s),
and two at most are kept. A stick at 50 Hz thus leaves on receipt even when a command comes a
little early or two come bunched by the network, and a faster source is held to 50 a second; a
zero after a zero needs a token too. (A hard gap of `min_send_gap` from the last send held most
commands of a 50 Hz stick for a tick and lost about one in six.) Without a new command the timer
sends the last one again after 1/`control_frequency` s (the keepalive), so the robot gets at least
`control_frequency` commands a second as before, and `cmd_timeout` and `zero_hold` work as before:
the commands end `cmd_timeout` + `zero_hold` (1.5 s) after the last `cmd_vel`. At most 2 +
1/`min_send_gap` commands leave in any second (52), plus the zeros that stop. `cmd_vel` is
KeepLast(1), reliable and volatile (a late command is dropped for the newer one), and it shares a
callback group with the control timer, off the IMU and odometry callbacks. `send_on_command` stays
off until the robot is shown to take 50 commands a second (Verify on the robot); `false` is the
rollback: the 20 Hz tick, as before.

**Charging.** `dock` starts the vendor's auto-charge (`Charge` 1) and the robot's motion host
runs all of it: it sets the Navigation usage mode itself, walks to the dock and charges; on
`undock` (`Charge` 0) it leaves the dock, or stops on the way there, and sets the regular usage
mode a few seconds after the end (3.8 s after a cancel, CD1 PRO). Anything else that moves the
robot meanwhile breaks the task: velocity commands in the middle of the exit drove the robot
away until the exit timed out (`0x940A`, `Charge` 4 error), a gait call was accepted in the
middle of the exit, and a motion state change while charging raises `0x9411`. So the driver
keeps its hands off from the `dock` call (before `Charge` 1 leaves), while the robot reports any
`Charge` but 0 (docking, charging, undocking, error, on the dock without current, charging by
cable), and for `charge_settle_sec` (5 s) after the robot reports idle again:

- `cmd_vel` is dropped, zeros included: nothing is sent at the control rate and no zero on
  shutdown (log: `cmd_vel ignored: <why>`, every 10 s at most);
- no take of control;
- `stand_up`, `sit_down`, `control_right`, `flat_gait`, `stairs_gait` and `dock` refuse, with
  the reason (`dock` clears a task in error, below; the reason then ends `; dock clears it`);
- `emergency_stop` (people first: it breaks the task, `Charge` 4) and `undock` always pass;
- `diagnostics` is WARN, `control not held: <why>` (ERROR while the robot lists a fault:
  `fault: <faults>; control not held: <why>`); the log says when it starts and ends.

`dock` sends `Charge` 1 only while the robot reports idle (`Charge` 0): the robot refused it,
`Not allowed operation`, while its task ran or was in error, and accepted it in the regular and
in the Navigation usage mode alike. It decides on a basic status the robot sent after the call
came (up to one status period, 0.5 s; none within `request_timeout`: `not sent: no basic status
from the robot in 3.0 s`): after a reconnect the state keeps the earlier connection's `Charge`
until the first one, and a task started meanwhile must not get the zero or `Charge` 1. Before
`Charge` 1 the driver sends one zero velocity (Dharma's motion stops) and nothing else: no usage
mode, gait or posture. A refused `dock` ends the hold at once; an accepted one (or one without an
answer) holds until the robot reports its task, or reports idle for `charge_settle_sec` after the
answer (no task started). A robot that reports no `Charge` stays held after `dock` until
`undock`. `dock` clears a task in error once (below). Once the task is over the robot stands in
the regular usage mode with the basic gait, like a robot stood up by the vendor remote: a
deliberate drive command takes control (above), zeros and a stick at rest never do; or `stand_up`
/ `control_right`. A second call while a `dock` call runs answers `busy: a dock call runs;
charge_state shows where it is`.
Dharma's bridge stands down for the task too (no sticks, navigation paused, the field `off` in the
app) with `drive.charge_state_topic: charge_state`, set in `dharma_robots/s10/stack.yaml`.

**Clearing a task in error** (`dock_auto_clear`, on by default). The vendor's task in error
(`Charge` 4, after an arrival timeout `0x9409` for one) refuses `Charge` 1, `0xE008` `Not allowed
operation`, until it is cleared. `dock` then clears it, once per call: `Charge` 2 (the forced
reset: it ends the task and its error, and cuts the charging current), up to `dock_clear_timeout`
(5 s) for the robot to report idle, then `Charge` 1 once more. The robot in error is cleared
first; after a `Charge` 1 refused as not allowed the driver waits for the robot's next basic
status and clears only if it reports error. A `Charge` 1 refused while the robot reports idle is
answered as it came (`not cleared: dock clears only a task in error`): a task the robot has just
started, by the vendor remote or app, may not show in its report yet, and `Charge` 2 would end it.
`Charge` 2 never goes while the robot reports idle, its task (docking, charging, undocking, on the
dock without current, charging by cable) or no `Charge`, nor on a `Charge` from before the call or
from an earlier connection. Nor after an `emergency_stop` since the last `stand_up` or
`control_right`: a person stopped the robot (people first, the stop breaks the task), so `dock`
refuses as without `dock_auto_clear` (`...; not cleared: emergency_stop was called since the last
stand_up or control_right`) and the vendor remote or app clears it; the clear is for the task's
own errors (`0x9409`, `0x940A`). The driver's hands stay off all along, from before the first
request until the robot reports its task or the call fails (no velocity, not even the zero before
the second `Charge` 1, and no usage mode, gait or posture), and an `emergency_stop`, an `undock`
or a lost link during the call stops it before its next request. The answer and the log say each
step:

- `cleared the vendor's charge error (Charge 2), then autonomous charging started: ...`;
- `Charge 1 was refused (Not allowed operation, charge_state error): cleared the vendor's charge
  task (Charge 2), then autonomous charging started: ...`;
- on failure the step, the robot's `charge_state` and charge faults, and `the vendor remote or
  app may be needed`; refused again while the robot stays idle, that the vendor's auto-charge may
  want the basic gait, which the driver never sets by itself.

A call that clears makes up to three requests (`request_timeout` each, 3 s; the robot answers in
1 to 2 s) and waits up to three times for the robot's report (a basic status from after the call,
2 Hz; the next one after a refusal; idle after `Charge` 2, up to `dock_clear_timeout`): it can
take longer than Dharma's `commands.robot_call_timeout_sec` (10 s). The app then shows `<service>
did not answer` while the call goes on in the driver; `charge_state` shows where it went, and
another call meanwhile answers `busy: a dock call runs`. `dock_auto_clear: false` keeps the
earlier behaviour: `dock` refuses while the robot reports error (the vendor remote or app clears
it) and answers a refused `Charge` 1 as it came.

**Behaviour.**
- Starts without the robot: logs once (`waiting for the robot`), `diagnostics` ERROR with
  `connected: false`, retries every `reconnect_period`.
- Link lost (no status report for `link_timeout`, 1 s): the command is dropped, `diagnostics`
  ERROR, reconnects by itself; no stale command is sent after the reconnect, and no command at
  all before the new connection's first basic status (until then the usage mode and `Charge` are
  the earlier connection's, and the motion report may come first).
- The driver never moves the robot on its own; only `cmd_vel` and the services move it.
- SIGINT / SIGTERM: one zero velocity (none during the vendor's charge task), then the
  connection closes; no velocity command leaves after that zero, though the executor still runs
  the `cmd_vel` callback meanwhile.
- One control connection: run one driver per robot, and no other protocol client that commands.

<details>
<summary><b>s10_driver_node: parameters</b> (<a href="s10_driver/config/s10_driver.yaml">s10_driver.yaml</a>)</summary>

| Parameter | Default | Meaning |
|---|---|---|
| `model` | `s10` | `s10` or `m20s`: state codes, limits, joint names |
| `robot_ip`, `port` | `10.21.33.103`, `30003` | motion host, protocol port |
| `transport` | `tls` | `tls` or `tcp` |
| `tls_verify`, `tls_ca_file` | `false`, empty | check the robot's certificate (self-signed: give it, or its CA, as a PEM file); false logs a warning at start |
| `heartbeat_rate` | `2.0` | Hz, at least 1 |
| `link_timeout`, `reconnect_period`, `connect_timeout` | `1.0`, `1.0`, `2.0` | s |
| `request_timeout`, `stand_timeout` | `3.0`, `15.0` | s: the robot's answer to a command (and `dock`'s wait for a basic status from after the call); standing |
| `take_control_on_cmd_vel`, `take_control_retry_sec` | `true`, `2.0` | without control, a drive command takes it while the robot stands (Control above); s without a take after a failed take (after `emergency_stop`: none until `stand_up` or `control_right`) |
| `charge_settle_sec` | `5.0` | s the driver keeps its hands off after the robot reports idle again at the end of the vendor's charge task (Charging above); also how long idle reports after an accepted `dock` may come before the robot reports its task |
| `dock_auto_clear`, `dock_clear_timeout` | `true`, `5.0` | `dock` clears a task in error once (`Charge` 2, then `Charge` 1 again; not after an `emergency_stop`; Clearing above); s it waits for the robot to report idle after that `Charge` 2 |
| `velocity_via`, `nav_cmd_topic` | `protocol`, `/NAV_CMD` | `topic` needs `-DWITH_DRDDS=ON` |
| `control_frequency` | `20.0` | Hz, velocity commands (`topic`: 10 Hz); with `send_on_command` the keepalive: the last command again after 1/`control_frequency` s without one |
| `send_on_command`, `min_send_gap` | `false`, `0.02` | `protocol` only: each `cmd_vel` sent on receipt, one per `min_send_gap` s on average with a burst of two (a held command goes at the 100 Hz tick; the zero that stops, at once); `false`: at `control_frequency` (Sending cmd_vel above) |
| `cmd_timeout`, `zero_hold` | `0.5`, `1.0` | s without `cmd_vel` before zero; s of zeros before the driver stops sending |
| `max_vx`, `max_vy`, `max_wz` | `1.67`, `0.4`, `1.0` | the clamp |
| `odom_frame`, `base_frame`, `publish_tf`, `odom_rate` | `odom`, `base_link`, `false`, `50.0` | |
| `odom_yaw_source` | `imu` | `imu`: heading from the IMU orientation; `integrate`: from the yaw rate |
| `imu_source`, `imu_input_topic`, `imu_frame` | `topic`, `/IMU`, `imu_link` | `protocol`: 10 Hz IMU from the motion report, where `/IMU` is not visible; `none` |
| `joint_names` | 16 names | MotorStatus order: LF, RF, LB, RB × HipX, HipY, Knee, Wheel |

</details>

<details>
<summary><b>What the driver sends</b></summary>

| Request | Type | Command | Items |
|---|---|---|---|
| heartbeat | `0x00100064` | `0x00000005` | |
| usage mode | `0x00100002` | `0x00500002` | `Mode`: 1 Navigation |
| motion state | `0x00100001` | `0x00200002` | `MotionParam`: 1 stand, 4 sit, -2 soft emergency stop |
| gait | `0x00100001` | `0x00300002` | `GaitParam`: `0x3002` flat, `0x3003` stairs (navigation) |
| velocity | `0x00100001` | `0x00110002` | `X`, `Y` (m/s), `Yaw` (rad/s); `Z`, `Roll`, `Pitch` 0; no answer |
| autonomous charging | `0x00100004` | `0x00100002` | `Charge`: 1 start (only while the robot reports idle), 0 stop, 2 the forced reset (only from `dock` with `dock_auto_clear`, while the robot reports its task in error) |

Every request but the velocity command gets the robot's call status response; its `ErrorCode`
becomes the service's `success` and `message`.

</details>

**The robot's own topics.** `/LIDAR/POINTS` (`sensor_msgs/PointCloud2`, 10 Hz; on the S10 Pro
the front and rear LiDAR merged) stays as the robot publishes it: Dharma's robot folder points
at it. `/IMU` (`sensor_msgs/Imu`, 200 Hz) is republished as `imu`. `/MOTION_INFO`,
`/CHARGE_STATUS` and `/fault_aggregator` are not read (their `drdds` layouts are not needed: the
protocol reports the same).

**Vendor navigation off.** On the S10 Pro the vendor's navigation runs on the navigation host
(`10.21.33.106`). DEEP Robotics support advises stopping its services `global_planner`,
`localization`, `planner` and `traversability_estimation` there to free CPU and memory; the
vendor navigation is then gone, auto-charge keeps working (it does not need them). How to stop
them and keep them off at boot is in appendix 2, "Robot Service Status Inquiry and Management",
of DEEP Robotics' M20 development guide (DingTalk), which applies to the S10 as well; the S10
guide does not include it.

## Dharma

The robot's config folder is [`dharma_robots/s10`](https://github.com/DarmawanRobotics/dharma_robots/tree/main/s10):
namespace `s10`, the footprint and limits from the guide (the braking values still to measure),
the LiDAR `/LIDAR/POINTS` (`pointcloud2`), the IMU `/s10/imu`, and the driver's `odom` as
odometry (`method: external`, `mode: topic`: Dharma's localization turns it into
`odom → base_link`, so the driver keeps `publish_tf: false`).

```bash
# this workspace first, then Dharma's
VENDOR_SETUP=$HOME/vendor_ws/install/setup.bash
source $VENDOR_SETUP && source ~/dharma/install/setup.bash
ros2 launch dharma_bringup robot.launch.py config:=$HOME/dharma_robots/s10 robot_driver:=s10_bringup
```

`charge_state` says `charging` only for the robot on its dock (`Charge` 2): Dharma's dock
localization (`dharma_robots/s10`, `dock.enabled`) takes `charging` for the robot lying on its
charging pile, at the site's docked pose. Charging by cable (`Charge` 6) is `line_charging`, which
Dharma's bridge and docking treat as a charge task like the others. A driver from before
`line_charging` reported cable charging as `charging`: with it, Dharma took a robot charging by
cable for one on its pile.

`robot_driver:=s10_bringup` starts this bringup with `namespace:=s10`; leave it out when the
bringup runs as its own service. At boot, `~/dharma/scripts/setup.sh install service` with
`DHARMA_ROBOT_CONFIG=$HOME/dharma_robots/s10` and `VENDOR_SETUP` as above (the
[dharma_robots README](https://github.com/DarmawanRobotics/dharma_robots#start-at-boot)).
Check the running driver with `scripts/check_driver.py --namespace s10` in Dharma.

## Safety

- The robot's hardware emergency stop and the vendor remote stay in reach: the driver's
  `emergency_stop` is a soft stop sent over the network.
- Before the first run with Dharma, verify the command timeout on the robot: stand it up, send
  `cmd_vel` for a second, stop sending, and watch it stop within `cmd_timeout` (0.5 s). Repeat
  with the link pulled (Ethernet unplugged): the robot's own 2 s heartbeat timeout must stop it.
- Switch gaits only when the robot stands still, and to `stairs_gait` before the stairs, never
  on them (the guide's rule; the driver refuses while it moves).
- A drive command takes control back from a vendor remote or app that set the regular usage mode,
  once the robot stands still: set `take_control_on_cmd_vel: false` where they must keep it.
- `Charge` 2 (forced charging reset) ends the vendor's task and its error, and cuts the charging
  current: the driver sends it only from `dock`, once per call, while the robot reports its task
  in error in a basic status from after the call, never while it is idle, docks, charges or
  leaves the dock, nor after an `emergency_stop` (Clearing above); `dock_auto_clear: false` turns
  it off.
- During the vendor's auto-charge only `emergency_stop` and `undock` reach the robot (Charging):
  the vendor's task checks for obstacles (`0x9407`, `0x9408`) and stops on them, so the dock
  belongs in a room without people, the vendor remote in reach.

## Verify on the robot

Written from the guides only. On the first robot, check and note:

- [x] `/IMU` and `/LIDAR/POINTS` are visible on the user computer (confirmed on the robot).
- [ ] Which computer runs the packages (the user computer, NOS `10.21.33.106` on the Pro).
- [ ] TLS handshake on `10.21.33.103:30003` with OpenSSL defaults (TLS version, cipher); the
      certificate (`openssl s_client -connect 10.21.33.103:30003 -showcerts`) and, to check it,
      `tls_verify: true` with that certificate as `tls_ca_file`.
- [ ] Status reports arrive on the TLS connection that sends the heartbeat (the guide: "to the
      IP and port that sends the heartbeat"), and a message split into sub-packets (device
      report) joins.
- [ ] The codes: the call status response arrives for usage mode, motion state, gait and
      charging (Type and Command as sent), `ErrorCode` 0.
- [ ] `stand_up`: the motion state reached after the stand (1 or 17), then the gait `0x3002`.
- [x] Usage mode and gait calls are answered; the gaits `0x3002` and `0x3003` switch while
      standing. A stand while in RL control (17) gets no answer, so `stand_up` skips it there
      (CD1 PRO).
- [ ] Taking control on a drive command: on a robot stood up by another tool (RL control,
      regular, basic gait), a pushed stick sets the Navigation usage mode and the flat
      navigation gait, and the robot drives after the take; nothing is sent while it sits or
      after `emergency_stop`. Whether `MotionState` changes before the robot answers a sit or
      soft stop (a take waits for the reports after the answer only).
- [ ] Velocity command units and signs: +X forward, +Y left, +Yaw counter-clockwise, in m/s and
      rad/s, accepted at 20 Hz; the robot stops on zero.
- [ ] Motion report `LinearX`, `LinearY`, `AngularZ`: body frame, units, signs (`odom` follows a
      measured 2 m straight run and a 90° turn).
- [ ] `/IMU` orientation holds a yaw (`odom_yaw_source: imu`), counter-clockwise positive;
      else `integrate`.
- [ ] IMU mounting: the manual gives no rotation (`imu_rpy` 0 0 0); DEEP Robotics' URDF has
      `1.57 1.57 0` and another position. Compare `/IMU` gravity with the robot standing level.
- [x] `/LIDAR/POINTS` header `frame_id`: `lidar_link` (read on the CD1 PRO), in the URDF
      (= `base_link` within 1 mm) and in the Dharma robot folder (`sensors.lidar.main.frame`).
- [ ] LiDAR mounting: yaw -3.14159, pitch -1.5707 (front) from the manual, against the cloud.
- [ ] Joint angles in radians, in the order of the manual; the wheel entry is an angle.
- [ ] `BatteryLevel` in % (0..100); `charge` per battery.
- [ ] `Charge` 5 (`onPiling`) is "on the dock, no current" (mapped to `error`); `undock` (Charge
      0) makes the robot leave the dock (`undocking`).
- [ ] `Charge` 6 (`line_charging`) while charging by cable, never on the dock, and `Charge` 2 on
      the dock only: `charge_state` then says `line_charging` and `charging`.
- [x] `Charge` 1 is refused (`0xE008`, `Not allowed operation`) while the vendor's task runs or is
      in error, and accepted in the regular and in the Navigation usage mode (CD1 PRO). The task
      sets the Navigation usage mode at its start and the regular one after its end (3.8 s after
      a cancel during docking, the basic gait).
- [ ] Hands off during the vendor's task: from `dock` to idle and `charge_settle_sec` after,
      nothing but `emergency_stop` and `undock` reaches the robot (driver log `hands off: ...`),
      and a stick push neither moves the robot nor takes control.
- [ ] A full exit from charging (`undock` while charging, never seen to the end): its end state
      (`Charge` 0, regular usage mode, basic gait, standing in front of the dock) and how long
      after `Charge` 0 the robot still changes its state (within `charge_settle_sec`).
- [ ] Whether `undock` clears `Charge` 4 (error), or only the vendor remote or app does; whether
      the gait matters for `Charge` 1 (the refusals in the flat navigation gait came while the
      task was in error).
- [ ] Abnormal report: the 2 Hz report lists every active fault (a fault is kept while listed with
      `Type` 1).
- [ ] The soft emergency stop `-2` and what the robot does after it (stand again with `stand_up`).
- [ ] The robot accepts commands from the driver while the vendor remote is on, and whether the
      remote takes over (no arbitration is documented).
- [ ] `velocity_via: topic` only: the `drdds` message layout (`NavCmd`, `MetaType`, `Timestamp`,
      `NavCmdValue`) matches the robot's (`ros2 interface show drdds/msg/NavCmd` there).
- [ ] With the vendor navigation services stopped, `dock` still docks.
- [ ] `send_on_command: true` (T3), with the TCP frames captured on the user computer: from a
      `/s10/cmd_vel` message to its velocity frame p50 at most 1 ms and p99 at most 5 ms, for
      zeros and for a stick at 50 Hz (none lost); no more than 55 frames a second with a stick
      held at 50 Hz (the pacer allows 52); the command timeout as before: the frames end
      `cmd_timeout` + `zero_hold` (1.5 s) after the last command (a stop within `cmd_timeout`,
      Safety); no velocity frame during the vendor's task, checked during a `dock` with the owner.
      The robot takes 50 velocity commands a second (the vendor's rate test) before
      `send_on_command` is on by default; until then, and to roll back, `send_on_command: false`.
- [ ] `dock` clearing: `Charge` 2 while the task is in error, how long until the robot reports
      idle (within `dock_clear_timeout`), and `Charge` 1 starting the task after it; whether a
      `Charge` 1 is ever refused while the robot reports idle (the driver does not clear it), and
      whether it then needs the basic gait.

## Develop

CI ([ci.yml](.github/workflows/ci.yml)) runs on every push and pull request, in the
`ros:jazzy` container: build (also with `-DWITH_DRDDS=ON`), `colcon test` (the `deep_protocol`
gtests, the node against the fake robot, and the ament linters), the URDF through `check_urdf`,
the launch files parsed, and the driver started without a robot.

```bash
colcon build && colcon test && colcon test-result --verbose
ament_uncrustify --reformat s10_driver   # C++ format
```

Commits follow [Conventional Commits](https://www.conventionalcommits.org):
`feat(s10_driver): ...`, `fix(s10_description): ...`.

## License

[Apache License 2.0](LICENSE). The meshes and the body of the URDF come from DEEP Robotics'
[deep_robotics_model](https://github.com/DeepRoboticsLab/deep_robotics_model), BSD 3-Clause
License, Copyright (c) 2024, DeepRoboticsLab ([s10_description/meshes/LICENSE](s10_description/meshes/LICENSE)).
