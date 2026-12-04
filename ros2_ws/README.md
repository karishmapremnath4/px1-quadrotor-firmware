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

Twenty seconds with all four nodes up:

| topic | messages | rate |
|---|---|---|
| `imu/data_raw` | 19,818 | **989.9 Hz** |
| `imu/mag` | 19,807 | 989.3 Hz |
| `rangefinder` | 19,799 | 988.9 Hz |
| `odom` | 19,782 | 988.1 Hz |
| `rotor_thrust` | 19,786 | 988.3 Hz |
| `flight_state` | 40 | 2.0 Hz |

Final odometry `(0.000, 0.000, 1.200) m`, rotor thrust 1.947 N each,
state `HOVER faults=-`. A 1 kHz control loop closed through DDS pub/sub,
roughly 5,000 messages per second across five topics, no dropouts.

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

## Honest scope

This is ROS 2 wrapping existing firmware, developed on macOS via RoboStack.
The concepts, code and CLI are the same as a Linux install, but it has not
been run on Ubuntu, and `rviz2` has not been exercised.
