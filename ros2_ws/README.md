# px1_ros - PX-1 as a ROS 2 system

The flight controller firmware wrapped in ROS 2 nodes. **The firmware is
unchanged**: `firmware.py` binds to the same `libpx1.dylib` that the
simulation harness and the Cortex-M4 build use, through the C ABI that already
existed. No ROS type reaches the C++. The nodes are transport, not a rewrite.

## Nodes

| node | publishes | subscribes |
|---|---|---|
| `px1_sim` | `sensor_msgs/Imu`, `MagneticField`, `Range`, `nav_msgs/Odometry`, tf `world -> base_link` | `rotor_thrust` |
| `px1_control` | `rotor_thrust`, `flight_state` | all sensors, `planned_path` |
| `px1_planner` | `nav_msgs/Path`, `nav_msgs/OccupancyGrid` (both latched) | - |
| `px1_monitor` | - | everything; reports rates |

All standard message types, so rviz2 renders the path and the map with no
custom plugin.

## Running

```bash
cd ros2_ws
source env.sh                      # conda env, RMW, CYCLONEDDS_URI, workspace
colcon build                       # NOT --symlink-install, see below
ros2 launch px1_ros flight.launch.py
```

### Watching it fly

```bash
ros2 launch px1_ros flight.launch.py rviz:=true
```

That opens rviz2 on a saved config with nothing to set up by hand: the
airframe, the planned path, the occupancy grid, an odometry trail and the
rangefinder cone, with the fixed frame already set to `world`.

The airframe comes from `urdf/px1.urdf`, which is visual only and carries no
inertial or collision data; the physics stays in MuJoCo. Front rotors are red
and rear are black, which is the convention on a real airframe and is the
quickest way to read yaw in a live view.

`source env.sh` is not optional. It sets `PX1_ROOT`, and without it the nodes
resolve paths against the install tree and stop with a message saying so.

## Measured

### Throughput

Twenty seconds with all four nodes up:

| topic | messages | rate |
|---|---|---|
| `imu/data_raw` | 19,818 | **989.9 Hz** |
| `imu/mag` | 19,807 | 989.3 Hz |
| `rangefinder` | 19,799 | 988.9 Hz |
| `odom` | 19,782 | 988.1 Hz |
| `rotor_thrust` | 19,786 | 988.3 Hz |
| `flight_state` | 40 | 2.0 Hz |

A 1 kHz control loop closed through DDS pub/sub, roughly 5,000 messages per
second across five topics, no dropouts.

### A flown mission

![ROS 2 flight](../results/ros2_flight.gif)

Ten seconds of the system running. Every pose in that animation arrived on
`/odom` over DDS; `record_video.py` replays them through the detailed airframe
and writes the clip.

```bash
python record_video.py     # results/ros2_flight.mp4 and .gif
```


`record_flight.py` subscribes to `/map`, `/planned_path` and `/odom` and plots
what it receives. Nothing is replayed or reconstructed; every point on the
plot arrived over DDS.

```bash
source env.sh
ros2 launch px1_ros flight.launch.py &
python record_flight.py            # writes results/ros2_flight.png
```

![flown mission](../results/ros2_flight.png)

One run, 25 s, 25,003 odometry samples:

| | |
|---|---|
| plan | 4 waypoints, 7.40 m, 424 nodes expanded of 1,131 generated |
| map | 3,500 occupied cells |
| start | `(-3.00, -1.00)`, on the ground |
| goal reached | `(+3.11, +3.21, 1.15)` against a `(+3.12, +3.12, 1.12)` waypoint |
| altitude hold | settles on the commanded 1.12 m, 5 mm steady-state error |
| hover thrust | 1.947 N per rotor, 7.79 N total against a 7.79 N airframe |

The aircraft takes off, turns through the 1 m gap in the wall, and holds the
goal. States progress `TAKEOFF -> HOVER -> MISSION -> HOVER`, no faults.

## Three things that bite on macOS

**1. `colcon build --symlink-install` fails.** It calls
`setup.py develop --editable`, which modern setuptools removed. Use plain
`colcon build`. Rebuilding over an existing install fails the same way
(`--uninstall not recognized`), so `rm -rf build install log` first.

**2. DDS discovery needs explicit configuration.** The default is multicast,
which macOS does not reliably deliver over loopback. Nodes start, log
normally, and never find each other - a silent failure. `cyclonedds.xml`
forces unicast peer discovery on 127.0.0.1 and `env.sh` points
`CYCLONEDDS_URI` at it. Verified: a listener in one process receives a talker
in another.

**3. The `ros2` CLI discovery daemon is unreliable here.** `ros2 node list`
and `ros2 topic list` return nothing or hang, *even when pub/sub is working*.
That is why `px1_monitor` exists: it subscribes to every topic and reports
counts and rates directly, which proves the data flow without depending on a
tool that is broken on this platform.

## Four bugs this found

Wrapping the firmware in ROS 2 and then running it the way a stranger would
surfaced four defects that the single-process harness could not have shown.

**1. QoS mismatch, silent.** `px1_sim` publishes sensor data BEST_EFFORT. A
RELIABLE subscriber is incompatible with that, and DDS does not say so: it
simply delivers nothing. The rviz config and the recorder both asked for
RELIABLE and both received zero messages while every node logged normally.

**2. The physics spawn sat inside the wall.** `sim_node` set only `qpos[2]`,
leaving the airframe at `x = y = 0` - inside `wall_a`, which spans
x in [-0.25, 0.25] and y in [-6.0, 0.5]. Contact pinned it to the floor no
matter how hard the rotors pushed, and the firmware, which was working
correctly, logged a sane `TAKEOFF` the whole time. The spawn is now a
parameter the launch file ties to the planner's start, and `sim_node` warns if
the spawn is in contact with the scene.

**3. `env.sh` was bash-only.** macOS defaults to zsh, where
`${BASH_SOURCE[0]}` is empty and sourcing the script fails on a path that does
not exist. It now detects the shell.

**4. The recorder's time axis was a sample index.** It divided by an assumed
50 Hz while `/odom` runs at the physics rate, so the x axis read 20x long.

## Honest scope

This is ROS 2 wrapping existing firmware, developed on macOS via RoboStack.
The concepts, code and CLI are the same as a Linux install, but it has not
been run on Ubuntu.
