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
| Firmware | compiles, runs against the physics model, 11 defects found and fixed |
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

Drag to orbit, scroll to zoom, press play. The planned waypoints run straight at
the wall; the flown path curves through the 1 m gap and lands on the pad. Built
from the logged trajectory by `sim/make_viewer.py`, self-contained in one file
with no external requests.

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

Defects found by fault injection and frequency-response measurement: **11**.

## Randomised trials

Every figure above comes from one run of one scenario. That says nothing about
whether the controller holds on a vehicle it was not tuned for, so the same
hover is flown 500 times with the things never known exactly on a real
aircraft drawn at random: mass to within 10 percent, VIO or optical flow for
position, and IMU noise, 16 bit quantisation, turn on bias and up to 200 us of
scheduler jitter.

| | |
|---|---|
| Held within 10 cm radial | **470 of 500, 94.0 percent** |
| Lost control | 0 of 500 |
| Radial error, settled, median | 4.89 cm |
| p95 | 8.89 cm |
| p99 | 11.82 cm |
| Worst run | 13.98 cm |
| VIO, 270 runs | median 4.47 cm |
| Optical flow, 230 runs | median 5.34 cm |

The 6 percent that miss are the point. A controller that held every time under
a 10 percent mass error and 5 cm of position noise would mean the trial was
too easy, not that the controller was good.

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
