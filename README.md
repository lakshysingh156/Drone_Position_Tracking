# Drone Position Tracking Dashboard

A ROS 2 dashboard for a PX4 drone running in Gazebo SITL. It shows the drone's live X, Y, Z position,
altitude, armed/disarmed state, flight mode, velocity and GPS in a Matplotlib window, along with a
top-down flight path map and an altitude graph. A small demo flight node arms the drone, takes off,
flies a square or a circle and lands, so the dashboard has real movement to show.

![Dashboard](docs/img/dashboard.png)

Circle mode (`demo --circle`):

![Circle flight](docs/img/circle.png)

## What it does

- Subscribes to PX4 position and status topics on ROS 2
- Shows X (North), Y (East), Z (Down), altitude up, 3D speed, heading, GPS and current flight mode
- Shows ARMED (red, pulsing) or DISARMED
- Draws the flight path on a top-down map, colored by altitude
- Draws a rolling altitude vs time graph
- Shows WAITING or NO LINK when PX4 or the bridge is not running, so old values are never shown as live
- `demo_flight` node flies a square or circle in OFFBOARD mode, then lands and disarms

## Stack

| Part | Version |
|---|---|
| PX4-Autopilot (SITL) | v1.14.4 |
| Gazebo Classic | 11.10.2 |
| ROS 2 | Humble |
| Micro XRCE-DDS Agent | v2.4.2 |
| px4_msgs | release/1.14 |
| Python | 3.10 |
| Matplotlib | 3.10.9 |
| NumPy | 2.2.6 |
| OS | WSL2 Ubuntu 22.04 on Windows 11 |

## How it works

```
Gazebo Classic  -->  PX4 SITL  -->  MicroXRCEAgent  -->  ROS 2 topics  -->  dashboard node
(iris, physics)      (uORB)         (UDP 8888)           /fmu/out/*        (Matplotlib)

                     PX4 SITL  <--  MicroXRCEAgent  <--  /fmu/in/*  <--  demo_flight node
```

1. Gazebo simulates the iris quadcopter (physics and sensors).
2. PX4 SITL runs the real PX4 flight controller firmware on the PC instead of on a flight board.
   It publishes its state on internal uORB topics like `vehicle_local_position` and `vehicle_status`.
3. PX4's `uxrce_dds_client` streams those topics to MicroXRCEAgent on localhost port 8888, and the
   agent publishes them on ROS 2 as `/fmu/out/*`. Start the agent before PX4.
4. The dashboard node subscribes to three topics, keeps the latest values in a small thread safe
   store, and redraws the figure at about 15 Hz. ROS callbacks only write to the store, Matplotlib
   only reads a copy on the main thread.
5. `demo_flight` publishes `/fmu/in/offboard_control_mode` and `/fmu/in/trajectory_setpoint` at 20 Hz
   to fly in OFFBOARD mode, and sends `/fmu/in/vehicle_command` to arm, change mode and land. It
   reads the drone's own position and status back from PX4 to decide when each step is done.

PX4 uses the NED frame: X is North, Y is East, Z is Down, so altitude up is -Z. The map plots East
on the X axis and North on the Y axis so North is up. `heading` is yaw in radians clockwise from
North. `vehicle_global_position` gives latitude and longitude in degrees.

QoS: PX4 publishes best effort, so the dashboard subscribes with BEST_EFFORT, VOLATILE, depth 1.
`demo_flight` publishes with BEST_EFFORT and TRANSIENT_LOCAL. The `ros2 topic` CLI defaults to
reliable, so pass `--qos-profile sensor_data` when using `ros2 topic echo`.

## Repo layout

```
Drone_project/
  README.md
  docs/img/                         screenshots
  ros2_ws/src/drone_dashboard/
    drone_dashboard/dashboard.py    telemetry node + Matplotlib dashboard
    drone_dashboard/demo_flight.py  offboard demo flight state machine
    launch/dashboard.launch.py
    package.xml, setup.py, setup.cfg, resource/drone_dashboard
  scripts/
    demo.sh                         one command tmux demo (agent, dashboard, PX4, flight)
    start_agent.sh                  runs MicroXRCEAgent udp4 -p 8888
    start_sim.sh                    runs PX4 SITL + Gazebo Classic iris (headless, --gui optional)
    start_dashboard.sh              runs the dashboard node
    demo_flight.sh                  runs the demo flight node
    sync_and_build.sh               copies the package into ~/ros2_ws and runs colcon build
    stop_all.sh                     kills tmux, agent, PX4, Gazebo and both nodes
  setup/
    install_ros2_humble.sh          ROS 2 Humble Desktop + build tools
    install_px4_sitl.sh             PX4 v1.14.4, Gazebo Classic, Micro XRCE-DDS Agent, px4_msgs
    setup_shell_env.sh              bashrc block, aliases (demo, stopdemo, dashboard, ros2ws)
    windows_create_shortcut.ps1     creates the "ROS 2 Terminal" desktop shortcut
```

## Running it

I run everything inside WSL2 (Ubuntu 22.04) on Windows 11. The desktop shortcut "ROS 2 Terminal"
opens Windows Terminal inside that WSL distro with ROS 2 and the workspace already sourced.

### One command

```bash
demo                      # square, 4 m altitude, 3 m side, 1 m/s
demo --circle             # circle, 3 m radius
demo --square --alt 5 --size 4 --speed 1.5
stopdemo                  # stop everything
```

`demo.sh` opens a tmux session called `drone_demo` with four panes: bridge agent, dashboard window,
PX4 SITL + Gazebo, and the demo flight. It waits for the `pxh>` prompt, waits 6 s for the bridge
and EKF to settle, then starts the flight. Detach with Ctrl-b d, re-attach with
`tmux attach -t drone_demo`. The first PX4 launch compiles PX4 and takes several minutes, after
that it comes up in about 20 s.

### Manual flow (4 terminals)

```bash
# 1. bridge (start this first)
bash ~/drone-dashboard/scripts/start_agent.sh

# 2. PX4 SITL + Gazebo (headless by default)
bash ~/drone-dashboard/scripts/start_sim.sh
bash ~/drone-dashboard/scripts/start_sim.sh --gui     # with the Gazebo window

# 3. dashboard
bash ~/drone-dashboard/scripts/start_dashboard.sh
ros2 launch drone_dashboard dashboard.launch.py       # same thing

# 4. demo flight (optional)
bash ~/drone-dashboard/scripts/demo_flight.sh --shape square --alt 4 --size 3 --speed 1
bash ~/drone-dashboard/scripts/demo_flight.sh --shape circle --size 3 --no-land
```

### Checking the raw topics

```bash
ros2 topic list | grep /fmu/out
ros2 topic echo --once /fmu/out/vehicle_status --qos-profile sensor_data
ros2 topic echo --once /fmu/out/vehicle_local_position --qos-profile sensor_data
```

The dashboard header shows the live rate of `vehicle_local_position` (around 130 to 140 Hz in
SITL). `ros2 topic hz` shows nothing on these topics because Humble's hz command has no QoS flag
and defaults to reliable.

### Dashboard flags

| Flag | Default | Meaning |
|---|---|---|
| `--headless` | off | draw without a window (Agg backend). Uses `--duration 15` if no duration is given |
| `--duration SEC` | - | exit after SEC seconds |
| `--snapshot PNG` | - | save the figure to a PNG file |
| `--snapshot-at SEC` | end | take the snapshot SEC seconds after start |
| `--rate HZ` | 15 | redraw rate |
| `--alt-window SEC` | 60 | time window of the altitude graph |
| `--trail-window SEC` | 120 | how much of the flight path to keep |
| `--min-span M` | 10 | map size in meters before it starts panning |

Headless snapshot example:

```bash
ros2 run drone_dashboard dashboard --headless --duration 20 \
    --snapshot docs/img/dashboard.png --snapshot-at 18
```

### Demo flight flags

| Flag | Default | Meaning |
|---|---|---|
| `--shape square\|circle` | square | square: home, +North, +North+East, +East, home. circle: starts at home |
| `--alt M` | 4 | altitude above takeoff |
| `--size M` | 3 | square side length, or circle radius |
| `--speed M/S` | 1 | horizontal speed along the path |
| `--no-land` | off | hover at the end instead of landing |

## ROS 2 topics

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/fmu/out/vehicle_local_position` | `px4_msgs/VehicleLocalPosition` | PX4 -> dashboard | NED position, velocity, heading |
| `/fmu/out/vehicle_status` | `px4_msgs/VehicleStatus` | PX4 -> dashboard | `arming_state` (1 standby, 2 armed), `nav_state` |
| `/fmu/out/vehicle_global_position` | `px4_msgs/VehicleGlobalPosition` | PX4 -> dashboard | lat/lon in degrees, alt AMSL in meters |
| `/fmu/in/offboard_control_mode` | `px4_msgs/OffboardControlMode` | demo_flight -> PX4 | position control flag |
| `/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | demo_flight -> PX4 | NED position + yaw, unused fields are NaN |
| `/fmu/in/vehicle_command` | `px4_msgs/VehicleCommand` | demo_flight -> PX4 | arm, set OFFBOARD mode, land |

PX4 rules that `demo_flight` follows: setpoints must stream at 2 Hz or more before OFFBOARD is
accepted (it streams 20 Hz for 2 s first), OFFBOARD drops if setpoints stop, unused setpoint
fields must be NaN (0 would mean "hold 0 m/s"), mode change is `DO_SET_MODE` param1=1 param2=6,
arm is `ARM_DISARM` param1=1, land is `NAV_LAND` (21).

## Troubleshooting

| Problem | Fix |
|---|---|
| Dashboard says WAITING FOR TELEMETRY | bridge not running, or started after PX4. Start the agent, then restart PX4 |
| Readouts show dashes, pill says NO LINK | PX4 is up but no `/fmu/out/*` arrives. Check `ros2 topic list`, look at the agent pane |
| `pxh>` never appears | PX4 is still compiling, or check `~/setup_logs/` and run `start_sim.sh` in a terminal to see the error |
| Dashboard window does not open | no display in the shell. Use the ROS 2 Terminal (WSLg), or `--headless --snapshot` |
| `ros2 topic echo` prints nothing | add `--qos-profile sensor_data` |
| `make px4_sitl` fails at `build_git_version.h` | NuttX submodule has no tags: `git -C ~/PX4-Autopilot/platforms/nuttx/NuttX/nuttx tag nuttx-12.12.0 HEAD` |
| MicroXRCEAgent build fails cloning Fast-DDS `2.12.x` | upstream removed that branch: `sed -i 's/set(_fastdds_tag 2.12.x)/set(_fastdds_tag v2.12.2)/' ~/Micro-XRCE-DDS-Agent/CMakeLists.txt`, then run cmake and make again |
| Flight never arms or stays in prestream | another node is publishing on `/fmu/in/*`, or PX4 is not connected to the agent on port 8888 |
| Old processes still running | `stopdemo` (`scripts/stop_all.sh`) |

## Setup from scratch

On a fresh Ubuntu 22.04 WSL distro (user with sudo), from the repo folder:

```bash
git clone https://github.com/lakshysingh156/Drone_Position_Tracking.git ~/drone-dashboard
bash ~/drone-dashboard/setup/install_ros2_humble.sh
bash ~/drone-dashboard/setup/install_px4_sitl.sh
bash ~/drone-dashboard/setup/setup_shell_env.sh
powershell -File setup\windows_create_shortcut.ps1    # optional, Windows side
bash ~/drone-dashboard/scripts/sync_and_build.sh
```

## My setup

| Item | Path |
|---|---|
| This repo | `C:\Users\Lakshay\Documents\Drone_project` (symlink `~/drone-dashboard` in WSL) |
| WSL distro | `Ubuntu-22.04` (`wsl.exe -d Ubuntu-22.04`) |
| ROS 2 workspace | `~/ros2_ws` (`src/px4_msgs`, `src/drone_dashboard`) |
| PX4 and Gazebo | `~/PX4-Autopilot` |
| XRCE agent | source and build in `~/Micro-XRCE-DDS-Agent`, installed to `/usr/local/bin/MicroXRCEAgent` |
| Build and run logs | `~/setup_logs/` |

To remove the whole environment: `wsl.exe --unregister Ubuntu-22.04` deletes the distro and
everything in it, then delete the desktop shortcut. The default WSL distro was not touched.
