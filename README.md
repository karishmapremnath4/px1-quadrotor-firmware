# PX-1 — Quadrotor Flight Controller Firmware

Embedded flight controller firmware in C++17, written to microcontroller
constraints and measured against a 3D rigid-body physics model in MuJoCo.

**Karishma Premnath** — MS Electrical and Computer Engineering, Northeastern University

---

## Scope, stated up front

This is firmware validated **in simulation**. It compiles for Cortex-M4 and the
image links and fits, but it has never been flashed and no board was built. The
MuJoCo model is the test bench; the firmware is the deliverable. Every number
below was measured, not estimated — `docs/RESULTS.md` gives the method for each.

| | |
|---|---|
| Firmware | compiles, runs against the physics model, 12 defects found and fixed |
| Cortex-M4 image | links and fits in flash |
| HIL link and target loop | **exercised over a loopback, 12000 frames, 0 faults** |
| Board bring-up code | written against RM0090, compiles, never executed |
| Hardware | none built |

## What it does

A quadrotor has four motors and six degrees of freedom, so it is underactuated —
it cannot translate sideways without first tilting. Position control must
therefore command attitude, which commands body rate. That forces three nested
loops at different rates, and a mixer that must decide what to give up when it
saturates.

- **Cascaded control** — position at 50 Hz, attitude at 250 Hz, rate at 1000 Hz,
  all off a single time base
- **Saturation policy** — when the exact mixer solution leaves the achievable
  thrust range, collective thrust is surrendered first and the moments are kept,
  because losing a moment is what makes a quadrotor flip. Measured: commanded
  roll moment held at 0.5000 of 0.5000 under saturation.
- **State estimation** — position/velocity Kalman filter, attitude from a
  complementary AHRS
- **Planning** — 26-connected A\* over an 8 KB occupancy grid, with path
  shortcutting and collision re-verification
- **ROS 2 deployment** — the same firmware wrapped as four nodes closing the
  1 kHz loop over DDS

## Live 3D replay

**[Open the interactive replay](https://karishmapremnath4.github.io/px1-quadrotor-firmware/results/viewer.html)**

A WebGL view of a real ROS 2 flight. Drag to orbit, scroll to zoom, press play.
Every position and attitude in it was received on `/odom` over DDS and written
to `results/flight.json`; the attitude is measured, not reconstructed from the
path. The walls are drawn translucent so nothing hides behind them, and the
aircraft is drawn twice its real size because 23 cm in a nine metre scene is
about ten pixels.

Rebuild it from a fresh flight with `python record_video.py` in `ros2_ws`,
then `python3 sim/make_flight_json.py`.

## Flight

![wall avoidance](results/flight_wall.gif)

The planner routes around a wall through a gap, the mixer holds attitude through
the turn, and the position loop tracks the shortcut path. Rendered from the same
MuJoCo model the firmware is tested against.

![mission](results/mission.gif)

![high fidelity render](results/hifi_hero.png)

## Measured results

| Result | Figure |
|---|---|
| Control tick cost | 0.29 µs against a 1 ms budget |
| Hover position hold | 1.85 mm → **0.61 mm** after correcting loop damping |
| Position loop damping | measured 0.30 against 0.70 design intent, then retuned |
| Mixer under saturation | roll moment held at 0.5000 of 0.5000 |
| A\* on an empty map | provably optimal, 25 nodes expanded for a 25-point path |
| Frozen SPI bus | detected in 21 ms |
| Magnetometer frame error | 67 m course deviation, traced and fixed |
| Deepest stack frame | 1640 bytes, in the planner's path shortcut |

Defects found by fault injection, frequency-response measurement and randomised trials: **12**.

## Randomised trials

Every figure above comes from one run of one scenario. That says nothing about
whether the controller holds on a vehicle it was not tuned for, so the same
hover is flown 500 times with the things never known exactly on a real
aircraft drawn at random: mass to within 10 percent, VIO or optical flow for
position, and IMU noise, 16 bit quantisation, turn on bias and up to 200 us of
scheduler jitter.

Wind is a steady horizontal push plus gusts, up to 1.5 N against a 7.8 N
vehicle, so about 19 percent of weight sideways.

| | |
|---|---|
| Lost control | **0 of 500** |
| Never left 50 cm radial | 386 of 500, 77.2 percent |
| Never left 25 cm | 212 of 500, 42.4 percent |
| Never left 10 cm | 78 of 500, 15.6 percent |
| Radial error, settled, median | 21.47 cm |
| p90 | 57.99 cm |
| p95 | 67.32 cm |
| p99 | 78.52 cm |
| Worst run | 107.60 cm |
| Still wind, 0 to 0.5 N | 116 runs, median 8.01 cm |
| 0.5 to 1.0 N | 251 runs, median 21.48 cm |
| 1.0 to 1.6 N | 133 runs, median 36.52 cm |
| VIO position | 270 runs, median 20.22 cm |
| Optical flow | 230 runs, median 22.70 cm |

The "never left" rows threshold each run's *worst instant*; the percentile
rows are the RMS over each run's settled window. Reproduce with
`python3 sim/montecarlo.py 500`; the seed is not fixed, so figures move by a
centimetre or two between runs.

Those are not flattering numbers and they are not meant to be. Hover is held
to a few millimetres in still air; under a fifth of the vehicle's weight in
sideways wind it is held to tens of centimetres, and the degradation with
wind load is monotonic. Nothing is lost in 500 trials.

### Defect 12, found by these trials

The first run of this sweep put the median at 40.8 cm, and the error scaled
almost exactly linearly with wind: 87 cm per newton, measured on a clean
steady-wind test with no noise and no gusts. Linear error against a constant
force is the signature of a proportional term carrying a load an integrator
should be carrying.

The position loop did have an integral term. Its LIMIT was the problem.
`ki * ilim` is the most acceleration the integrator can ever contribute, and
at ki 0.12 with ilim 1.0 that was 0.12 m/s^2 against the 1.27 m/s^2 that 1 N
of wind demands. It saturated within a second and the proportional term held
the rest as a standing offset.

| ki | ilim | integral authority | offset at 1 N |
|---|---|---|---|
| 0.12 | 1.0 | 0.12 m/s^2 | 86.76 cm |
| 0.12 | 10.0 | 1.20 | 38.21 cm |
| **0.30** | **8.0** | **2.40** | **2.05 cm** |
| 0.50 | 6.0 | 3.00 | 5.22 cm |
| 0.80 | 4.0 | 3.20 | 3.64 cm |

ki 0.30 with ilim 8.0 cut the steady offset at 1 N from 86.8 cm to 2.1 cm and
halved the median across the whole randomised sweep. The clamp was raised
rather than removed: an unbounded integrator still flips a quad that winds up
on the ground.

This is the kind of defect a single clean scenario cannot find. Still air
never loads the integrator, so the limit never binds and the number looks
perfect.

    python3 sim/montecarlo.py 500

## Hardware in the loop, without hardware

`hil_target.cpp` is the loop that will run on the dev board: it waits on a
framed request, ticks the firmware, and frames a reply. `hil_posix.cpp`
implements the same four porting hooks on pipes instead of a UART, so the
identical target side code can be flown as a subprocess with MuJoCo on the
other end of the link.

That is worth doing before a board exists, because it separates two kinds of
bug. Anything that breaks here is the protocol, the framing or the firmware.
Anything that breaks only on the board is the hardware or the four hooks in
`board_stm32f407.c`.

    python3 hil/run_hil.py --secs 12

      link: loopback subprocess
      flew 12.0 s, 12000 frames, faults = 0
      altitude settled 1.1989 m  +-1.82 mm
      horizontal drift 4.3 mm

The cycle counts it reports on loopback are host nanoseconds, not chip cycles,
and the script says so rather than quietly printing a number that looks like a
measurement. Only `board_stm32f407.c` changes when a board arrives.

## ROS 2

![ROS 2 flight](results/ros2_flight.gif)

Ten seconds of the real system: four ROS 2 Jazzy nodes over Cyclone DDS, every
pose in that animation received on `/odom`. The aircraft takes off, threads the
1 m gap in the wall, and holds the goal. Nothing is keyframed.

```bash
cd ros2_ws && source env.sh && colcon build
ros2 launch px1_ros flight.launch.py rviz:=true   # watch it live
python record_flight.py                           # or just plot it
```

| | |
|---|---|
| Distro, middleware | ROS 2 Jazzy, `rmw_cyclonedds_cpp` |
| Nodes | 4 separate processes: sim, planner, control, monitor |
| Sensor topic rate | about 990 Hz, roughly 5,000 messages per second over DDS |
| Plan | 3,500 occupied cells, 424 nodes expanded of 1,131, 4 waypoints, 7.40 m |
| Flown | goal held at (+3.09, +3.20, 1.15) against a (+3.12, +3.12, 1.12) waypoint |
| Altitude | settles 5 mm under the commanded 1.12 m |
| Hover thrust | 1.947 N per rotor against a 7.79 N airframe |

![planned against flown](results/ros2_flight.png)

The firmware carries no ROS dependency. The nodes load `libpx1.dylib` through
the plain C interface that already existed, which is why the same source still
cross-compiles to a Cortex-M4 where no ROS exists. `ros2_ws/README.md` covers
the four bugs that running it as a stranger would surfaced.

## Engineering constraints held throughout

Built with `-std=c++17 -Wall -Wextra -Werror -fno-exceptions -fno-rtti`.

- No heap — no `new`, `delete`, `malloc`, or STL containers
- No recursion, no variable-length arrays, no virtual dispatch
- All state sized at compile time
- Every operation that could exceed its storage returns a status code

## Layout

```
firmware/   the deliverable — control, mixer, AHRS, Kalman filter, planner
sim/        MuJoCo test bench, frequency response, plotting
hil/        host-target protocol over a CRC-framed link
target/     STM32F407 board hooks (written, never executed)
tests/      unit and integration tests
docs/       RESULTS.md — every measurement and its method
PROJECT.md  full design writeup and rationale
```

Build and run instructions are in [PROJECT.md](PROJECT.md).

## Related work

- [PPA-100 pick-and-place arm](https://karishmapremnath4.github.io) — force-controlled manipulator
- [WTS-100 water treatment skid](https://github.com/karishmapremnath4/wts-100-water-treatment-skid) — PLC control system
- [Portfolio](https://karishmapremnath4.github.io)
