# PX-1 - Quadrotor Flight Controller Firmware

**Folder:** `/Users/karishmapremnath/demo/drone-fw/`
**Owner:** Karishma Premnath - MS Electrical and Computer Engineering, Northeastern
**Started:** 2 Nov 2026

---

## What this is

A quadrotor flight controller written as real embedded firmware in C++17, tested
against a 3D rigid-body physics model in MuJoCo. The simulator is the test bench;
the firmware is the deliverable. No simulator code appears anywhere in the
firmware, so the same source compiles for a microcontroller unchanged.

## Why a quadrotor

A quadrotor has 4 motors and 6 degrees of freedom, so it is **underactuated**:
it cannot translate sideways without first tilting. Position control must
therefore command attitude, which commands body rate. That forces three nested
loops running at different rates, and a mixer that has to decide what to give up
when it saturates. A fully actuated machine such as a robot arm never forces
that structure. This is the reason the project is not a repeat of earlier work.

The honest risk, stated up front: a quadrotor PID stack is one of the most
commonly built hobby projects, and Betaflight / PX4 / ArduPilot are all open
source. "I wrote a flight controller" impresses nobody on its own. The value
has to come from measurement - where it breaks, what it costs per tick, and
what happens to the loops when something fails.

## Weighting

~45% embedded, ~35% robotics/algorithms, ~12% control, ~8% analog.

---

## Constraints held throughout

Compiled with `-std=c++17 -Wall -Wextra -Werror -fno-exceptions -fno-rtti`.

- No heap: no `new`, `delete`, `malloc`, or STL containers
- No recursion, no variable-length arrays
- No virtual dispatch
- All state in file-scope or member storage sized at compile time
- Bounded failure: every operation that could exceed its storage returns a
  status rather than growing

C++ is used for three things only, and nothing else:
1. `Vec3` / `Quat` operators, so attitude maths reads like the maths
2. `constexpr` airframe geometry, folded at compile time instead of recomputed
   every millisecond
3. Composable loop objects, so each PID owns its own integrator and two axes
   can never alias each other's state - a real bug class in C implementations

---

## Architecture

```
IMU (gyro + accel + mag, 1 kHz)
        |
        v
  Mahony AHRS on SO(3)  ->  attitude + gyro bias
        |
        v
 position loop (50 Hz) -> attitude loop (250 Hz) -> rate loop (1 kHz) -> mixer -> 4 ESCs
        ^                                                                    |
        |                                                                    v
 A* planner + occupancy grid                               failsafe / arming state machine
        ^
 barometer + downward rangefinder
```

All three loops run on integer subdivisions of a single 1 kHz tick, so there is
exactly one time base and no drift between loops.

---

## Files

### `sim/quadrotor.xml` - the 3D model

5-inch class quadrotor, X configuration.

| Property | Value |
|---|---|
| Mass | 794 g |
| Hover thrust | 7.79 N total, 1.95 N per rotor |
| Thrust-to-weight | 4.1 |
| Inertia (body frame) | Ixx 0.838e-3, Iyy 1.021e-3, Izz 1.468e-3 kg.m^2 |
| Arm length | 0.080 m rotor x/y offset from CoG |
| Rotor torque constant | 0.0107 m (drag torque / thrust) |
| Physics timestep | 0.5 ms |

Rotor numbering follows Betaflight convention looking down:
`r1 (-L,-L) CCW`, `r2 (+L,-L) CW`, `r3 (-L,+L) CW`, `r4 (+L,+L) CCW`.

Sensors: `gyro`, `accel`, `mag`, `quat`, `pos`, `vel`, `agl` (downward rangefinder).
Actuators: `m1`..`m4`, ctrlrange 0-8 N each.
Also carries a 160x120 FPV camera and an orange landing pad at (3, 2).

Izz > Iyy > Ixx, which is what a flat X-frame should give - verified, not assumed.
The IMU site is deliberately offset from the centre of gravity, like a real
flight controller board.

### `firmware/px1.hpp` - types and airframe constants

`Vec3`, `Quat`, `SensorFrame`, `State`, `Mode`, `Fault`, and the class
declarations. All airframe geometry is `constexpr` and must match the XML.

### `firmware/ahrs.cpp` - attitude estimation

Mahony complementary filter on SO(3). Chosen over an EKF deliberately: it is
what small flight controllers actually run, costs roughly 40 flops per update,
and has no matrix inverse to blow a 1 ms budget.

- Integral term estimates gyro bias, clamped to +-0.1 rad/s. This is the half
  that beats a plain complementary filter, and the half that must be clamped or
  a long hover walks it away.
- Accelerometer correction is **gated on magnitude** (6.0 to 13.5 m/s^2). Under
  acceleration an accelerometer does not point at gravity, so this is what stops
  a climbing manoeuvre from dragging the attitude estimate.
- Magnetometer corrects heading only, projected onto body z.

### `firmware/mixer.cpp` - thrust and moments to four rotor thrusts

Geometry (body: +x forward, +y left). Thrust `T_i` along +z at `(x_i, y_i)`
gives torque `r x F = (y_i T_i, -x_i T_i, 0)`; rotor drag adds `+-K T_i` about z.

```
Tt = T1 + T2 + T3 + T4
tx = L*(-T1 -T2 +T3 +T4)
ty = L*( T1 -T2 +T3 -T4)
tz = K*(-T1 +T2 +T3 -T4)
```

The four rows are orthogonal, so the inverse is exact.

**Saturation policy - the part worth defending in an interview.** A quadrotor
that clips a motor loses the moment it asked for, and losing a moment is what
makes it flip. So when the exact solution leaves [0, 8 N] the mixer surrenders
**collective thrust first and keeps the moments**. Only if the moments alone
still will not fit are they scaled down.

### `firmware/control.cpp` - cascaded PID

| Loop | Rate | Gains (kp, ki, kd) | Output limit |
|---|---|---|---|
| Rate roll | 1000 Hz | 0.028, 0.040, 0.00035 | 0.45 N.m |
| Rate pitch | 1000 Hz | 0.032, 0.045, 0.00040 | 0.45 N.m |
| Rate yaw | 1000 Hz | 0.040, 0.030, 0 | 0.20 N.m |
| Attitude roll/pitch | 250 Hz | 7.0, 0, 0 | 4.0 rad/s |
| Attitude yaw | 250 Hz | 3.0, 0, 0 | 2.0 rad/s |
| Position x/y | 50 Hz | 1.3, 0.12, 0.9 | 0.45 m/s^2 |
| Position z | 50 Hz | 5.0, 2.0, 2.6 | 9.0 m/s^2 |

Each loop is at least 4x slower than the one it commands, which is the condition
for the cascade to stay stable. Every integrator is clamped - a quad that winds
up on the ground flips on takeoff.

The position loop makes underactuation explicit: a horizontal acceleration
demand is rotated into the yawed body frame and converted to a tilt setpoint,
limited to 0.40 rad (~23 deg). Collective thrust is divided by
`cos(roll)cos(pitch)` or the craft sinks while banking.

### `firmware/px1.cpp` - scheduler, mode machine, failsafe

Modes: `Disarmed -> Takeoff -> Hover -> Mission -> Land`, plus a latched `Failsafe`.

Faults: `Tilt` (>60 deg), `Imu`, `Alt`, `Sat`, `Deadline`. Once latched the
machine will not re-arm.

Two decisions worth noting:
- **Stuck-IMU detection compares consecutive samples for equality**, not range.
  A frozen SPI bus keeps returning the last sample, which looks perfectly
  plausible to every range check. 20 identical ticks latches the fault.
- **Failsafe descends in place rather than cutting motors.** A cut from 1.2 m
  destroys the airframe; a controlled descent does not.

### `firmware/algo.hpp` / `algo.cpp` - onboard planning

The constraint that shapes every decision: a flight controller has ~192 KB of
RAM and must never fail by running out of it. A textbook A* keeps a g-score and
parent per cell, which for this grid would be **512 KB**. So this uses a fixed
node pool (2048 nodes) with an open-addressing hash index, and a plan that
exceeds the pool returns `PoolExhausted` rather than overrunning memory.
**Bounded failure beats unbounded success on an aircraft.**

- **Occupancy grid** - 64 x 64 x 16 cells at 0.25 m (16 x 16 x 4 m), one bit per
  cell = 8 KB. Branchless popcount. Outside the map reads as *occupied*, so the
  planner never routes through space it has no information about.
- **MinHeap<Cap>** - array binary heap, O(log n), templated on capacity,
  refuses overflow instead of growing.
- **A\*** - 26-connected, Euclidean heuristic (admissible because every edge
  cost is the true step length, so the first path found is optimal on this grid).
  Open-addressing hash with Knuth multiplicative hashing, because spatially
  sequential cell IDs cluster badly under plain modulo. Diagonal steps are
  rejected when both face neighbours are blocked, so a path cannot squeeze
  through a wall corner.
- **3D supercover line walk** - Amanatides-Woo style integer stepping, visits
  every cell a segment touches. Used for raycasting and visibility.
- **Shortcutting** - greedy line-of-sight, turns the grid staircase into
  segments a quadrotor can actually fly. O(n^2) worst case on a path capped at
  128 points, so bounded at ~16k visibility checks.

### `tests/test_all.cpp` - no framework, just a counter and a macro

---

## Results so far

**474 checks, 0 failures.**

| Test | Result |
|---|---|
| A* on empty map | 8.49 m vs straight-line 8.49 m - **provably optimal**, 25 nodes expanded for a 25-point path |
| A* around a wall with a gap | 29 points, 9.07 m |
| After shortcutting | **3 points, 8.61 m**, every segment re-verified collision-free |
| Mixer round-trip | reproduces demanded thrust and all three moments to 1e-4; every rotor inside [0, 8] N |
| Mixer under saturation | roll moment held at **0.5000 of 0.5000**, collective sacrificed |
| MinHeap | 200 random keys pop in sorted order; overflow refused |
| Occupancy grid | 243-cell wall; rays blocked through it, clear around it |
| Blocked goal / sealed region | returns a status code, never hangs |

25 nodes expanded for a 25-point path means essentially zero wasted search.

**Line counts:** 916 lines of firmware + 168 lines of tests.
A scan confirms no `new`, `delete`, STL container, exception, or virtual call.

---

## How to build and run

```bash
cd /Users/karishmapremnath/demo/drone-fw

# shared library for the Python harness
c++ -std=c++17 -O2 -Wall -Wextra -Werror -fno-exceptions -fno-rtti \
    -shared -fPIC firmware/*.cpp -o firmware/libpx1.dylib

# unit tests
c++ -std=c++17 -O2 -Wall -Wextra -fno-exceptions -fno-rtti \
    tests/test_all.cpp firmware/mixer.cpp firmware/control.cpp \
    firmware/ahrs.cpp firmware/algo.cpp -o /tmp/t && /tmp/t

# render the 3D model
python3 sim/views.py
```

Requires `mujoco` and `pillow` for the rendering only. The firmware and tests
have no dependencies beyond a C++17 compiler.

---

## Status

It flies. See `docs/RESULTS.md` for every measured number; the headlines:

| | |
|---|---|
| Hover | 1.1968 m, **+-0.61 mm** hold, 4.3 mm drift over 15 s |
| Square mission, 2 m legs | settles 17-60 mm, peak tilt 2.1 deg |
| Planned route around a wall | 7.78 m flown against 7.40 m planned, no contact |
| Firmware tick | p50 **0.29 us**, p99 0.67 us (~2.8% of a 1 ms budget scaled to an M4) |
| IMU freeze detected | **21 ms**, controlled descent |
| Position loss detected | **301 ms**, controlled landing |
| Survives | 30 rad/s roll impulse; 2.0 N wind (26% of weight) |
| Position sources that work | **all four**: perfect 16 mm, VIO 22 mm, optical flow 36 mm, GPS 538 mm |
| Unit tests | 474 checks, 0 failures |

### Six bugs found by closing the loop

None were caught by unit tests; each needed the whole loop running.

1. **The position loop differentiated a signal it already measured.** `kd` at
   50 Hz is a 50x multiplier; mm jitter became 0.26 deg of tilt command.
2. **A 90 deg frame mismatch between two correct components.** The estimator
   was self-consistent but its yaw was 88 deg off the frame the position sensor
   reports in, so every correction was applied nearly perpendicular to the
   error. Spiralled to 67 m. No part was broken; the convention between them was.
3. **`kFaultAlt` was declared and never raised.** Losing the position fix flew
   the aircraft open loop from 1.2 m to 0.022 m - on the ground - still
   reporting HOVER with no faults.
4. **The binding limit was not where it looked.** The position loop clamped to
   0.45 m/s^2 while the tilt limit allowed 4.2 - 7x of authority unreachable.
   Fixing it took wind rejection from 0.5 N to 2.0 N.
5. **The stuck-sensor detector grounded a healthy aircraft.** A hovering quad's
   true rate is below one gyro LSB, so a perfectly good quantised gyro reads
   byte-identical zero and the fault latched in 19 ms, before takeoff. Only
   visible once finite resolution is modelled.
6. **"No new sample" and "sensor lost" shared one branch.** A 10 Hz GPS has no
   new fix on 99.9% of ticks; treating that as a loss stripped the damping term
   out of the position loop and the vehicle fell.

### The error budget

With a realistic IMU, attitude error is dominated by **bias, roughly 50x over
everything else**. 16-bit quantisation contributes 0.0002 deg and sample jitter
0.0035 deg. Resolution and filtering are not the bottleneck; calibration is.

### Nine bugs found by closing the loop

7. **The attitude estimate was half the truth during manoeuvres.** A frequency
   sweep showed the aircraft pitching to 1.53x the commanded angle while the
   firmware reported 0.77x - accelerometer coupling the magnitude gate could
   not detect, because in tilted flight the specific force magnitude stays near
   g while its direction is wrong. Fixed by gating on the horizontal body
   component instead: a quadrotor's thrust is purely along body z, so
   horizontal specific force is translation, never tilt.
8. **The position loop's damping ratio was 0.30, not 0.70.** The second-order
   formula ignores the phase lag of the attitude and rate loops beneath it.
   Found with a swept frequency response; one gain took hover hold from
   +-1.85 mm to +-0.61 mm.
9. **Changing a gain by rebuilding the PID** discarded its integrator at the
   sensor's full rate.

### What two estimators cost, and what actually fixed it

A complementary filter and then a Kalman filter were built to compensate for
GPS's 150 ms of transport delay. Both destabilised the loop. After the damping
fix, 150 ms of lag turned out to cost **20 mm**, not the 9,829 mm that had
motivated them - roughly 400 lines written to compensate for a mistuned loop.

GPS now flies because the position loop is **scheduled from the delay the
driver reports**: effective delay (fix age plus zero-order hold) selects the
gain, with thresholds one step inside each measured stability limit. One
firmware matches the per-sensor optimum on all four sources.

The lesson, kept deliberately: **measure the plant before compensating for it.**
`sim/bode.py` found both the damping error and the attitude coupling, and took
one afternoon.

### On the target

Cross-compiles for an STM32F407VG with a hand-written linker script and
startup, GCC 14.3 for Cortex-M4F.

| | | |
|---|---|---|
| FLASH | 15,836 B of 1,048,576 | 1.51% |
| SRAM | 125,160 B of 131,072 | **95.5%** |
| Deepest stack frame | 1,640 B | `Planner::shortcut` |
| Dynamic allocation | none | verified with `nm`; `_sbrk` stubbed to fail |

The first link overflowed SRAM by 34,136 bytes. Flash is not the constraint;
RAM is, by a factor of sixty, and all of the imbalance is the A* node pool.
95.5% is a marginal fit, not a comfortable one.

## Next step

Register-level sensor drivers (SPI IMU, I2C barometer, timer PWM out), then
hardware-in-the-loop on a dev board to turn the cycle-count projection into a
measurement. Neither is started.

## Known limitations

- **No real silicon.** Every timing figure is host-measured and scaled.
- The Kalman filter (mode 2) is **disabled**; the raw path with gain
  scheduling beats it on every sensor tested.
- **Gains are reasoned and corrected by measurement, not optimally tuned.**
- The serpentine maze needs 256 KB of A* node pool and does not fit the
  target's 192 KB - planned but never flown.
- Wind is modelled as a steady force, not turbulence.

## Working rules for this project

- Never claim anything the code does not do. Every number in any write-up must
  come from a measurement that can be re-run.
- No inflated verbs in any resume or portfolio text: no led, owned, architected,
  spearheaded, drove, managed.
- The deliverable is the characterisation, not the demo. A project that never
  failed has no findings.
