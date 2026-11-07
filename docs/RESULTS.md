# PX-1 - Measured Results

All numbers produced by `sim/fly.py` driving `firmware/libpx1.dylib` against the
MuJoCo model at 1 kHz. Every figure here is re-runnable.

Host: Apple Silicon Mac. Target scaling factors are stated where used and are
estimates, not measurements - no STM32F407 has executed this code.

---

## 1. Hover

| | |
|---|---|
| Commanded altitude | 1.2000 m |
| Settled altitude | **1.1989 m** (1.1 mm error) |
| Altitude hold | **+-1.85 mm** (1 sigma, 4 s window) |
| Horizontal drift | **4.2 mm** over 15 s |
| Yaw estimate error vs truth | **0.00 deg** |

## 2. Square mission, 2 m legs

| Leg | Time to 10 cm | Settled error | Peak tilt |
|---|---|---|---|
| (0,0) -> (2,0) | 6.80 s | 17.5 mm | 1.8 deg |
| (2,0) -> (2,2) | 6.83 s | 47.0 mm | 1.9 deg |
| (2,2) -> (0,2) | 7.02 s | 58.7 mm | 2.1 deg |
| (0,2) -> (0,0) | 7.04 s | 60.4 mm | 2.1 deg |

Altitude never deviated more than 68 mm during the whole square.

## 3. Execution time

200,000 samples, firmware call only, ctypes overhead subtracted.

| | us |
|---|---|
| p50 | **0.29** |
| p99 | 0.67 |
| p99.9 | 1.79 |
| max | 42.04 |

Against the 1000 us budget at 1 kHz, p99 is **0.07%** of the tick on this host.
Scaled for a 168 MHz Cortex-M4 at 60x, that is ~27.5 us, **2.8% of budget**.

**The control loop is not the deadline risk. The planner is.**

## 4. A* node pool - a measured limit

The pool is fixed at compile time; a plan that exceeds it returns
`PoolExhausted` rather than overrunning memory.

| Scenario | Nodes generated | Pool needed | RAM | p50 time |
|---|---|---|---|---|
| Empty 6x6 m traverse | 372 | 2048 | 32 KB | 6 us |
| One wall with a 1 m gap | **2,235** | **4096** | 64 KB | 706 us |
| Serpentine maze, 9 walls | **13,398** | 16384 | **256 KB** | 3,114 us |

Findings:
- A single obstacle between start and goal raises the search **6x** (372 ->
  2,235 nodes), even though the heuristic is near perfect on open ground
  (25 expansions for a 25-point path).
- The original 2048-node pool returned `PoolExhausted` on a realistic map.
  Raised to 4096 (~64 KB).
- **The maze does not fit the target chip at all.** 256 KB exceeds the
  STM32F407's 192 KB of RAM. Not slow - impossible. At 3.1 ms on this host,
  ~186 ms scaled, it also misses a 100 ms replanning budget.

## 5. Flying a planned route

Physical wall at x=0 with a 1 m gap; planner map mirrors it inflated by 0.25 m.

| | |
|---|---|
| Plan | 4 waypoints, 7.40 m, 424 expanded, 1,131 generated |
| Flown | 7.78 m in 26.6 s |
| Waypoint errors | 119.8, 119.9, 120.0 mm |
| Wall contact | **none** |

## 6. Fault injection

| Fault | Detection | Outcome |
|---|---|---|
| IMU frozen (stuck SPI) | **21 ms** | controlled descent, touchdown 0.029 m, no mid-air cut |
| Position fix lost | **301 ms** | controlled landing, touchdown 0.039 m, 3 mm drift |
| 250 ms position blip | not raised | correctly ignored, flight continues |
| Re-arm with latched fault | - | refused |

## 7. Failure boundaries

**Roll-rate impulse:** recovers up to **30 rad/s** (peak tilt 56.1 deg); fails at
**32 rad/s**, where peak tilt 62.7 deg trips the 60 deg limit. The boundary sits
exactly at the configured fault threshold.

**Steady wind along +x** (weight = 7.79 N):

| Force | % of weight | Before fix | After fix |
|---|---|---|---|
| 0.5 N | 6% | held (1.14 m drift) | held (0.34 m) |
| 1.0 N | 13% | **lost, 4.24 m** | held (0.75 m) |
| 2.0 N | 26% | lost, 10.31 m | **held (1.77 m)** |
| 2.5 N | 32% | lost | lost |

---

## Bugs found by closing the loop

Four, none of which any unit test caught, because each needed the whole loop
running to appear.

### 1. Differentiating a signal that was already measured
The position PID carried `kd = 0.9`, computed as `(err - prev)/dt` at 50 Hz -
a 50x multiplier on the change. Millimetre jitter became ~0.26 deg of tilt
command. It was also redundant: the loop already subtracts measured velocity.
**Fix:** `kd = 0` on all three position axes; velocity damping set for a
damping ratio near 0.7.

### 2. A 90 degree frame mismatch between estimator and world
MuJoCo's default magnetic field is `[0, -0.5, 0]` (world -y). The AHRS defines
magnetic north as world +x. The estimator was perfectly self-consistent - every
internal check passed - but its yaw was offset ~88 deg from the frame the
position sensor reports in. The position loop rotates its correction by that
yaw, so every correction was applied nearly perpendicular to the error. The
vehicle spiralled to **67 m** before tripping the tilt fault.

No component was faulty. The *convention between two correct components* was
wrong. This is the single most instructive bug in the project.

**Fix:** the model now sets `magnetic="0.5 0 0"`, matching the convention a real
autopilot assumes after declination correction.

### 3. Losing the position fix crashed the aircraft silently
`kFaultAlt` was declared in the fault enum and **never raised anywhere**. With
no fix, the firmware held the last position, so every loop saw zero error and
flew open loop. The vehicle sank from 1.2 m to **0.022 m - on the ground -
still reporting mode HOVER with no faults set**.

**Fix:** a staleness counter; altitude falls back to the downward rangefinder
(still observable), velocity is zeroed rather than assumed, and `kFaultAlt`
latches after 300 ms into a controlled landing.

### 4. The acceleration limit, not the tilt limit, capped disturbance rejection
The position loop clamped its output to 0.45 m/s^2 - only 2.6 deg of tilt. The
23 deg tilt limit permits 4.2 m/s^2, so roughly **7x of the available control
authority was unreachable**. The vehicle lost position in a 1.0 N wind, 13% of
its own weight.

**Fix:** output limit raised to 4.0 m/s^2. Wind rejection went from 0.5 N to
**2.0 N**, and peak tilt now reaches 21-23 deg, confirming the tilt clamp is
finally the binding constraint.

---

## Honest limitations

- **No real silicon.** Every timing number is host-measured and scaled. The
  scaling factors are estimates.
- **Perfect sensors.** No noise, no quantisation, no bus latency, no vibration.
  The error-budget work that motivates this project has not been done yet.
- **Gains are reasoned, not optimally tuned.** They were set from bandwidth
  arguments and corrected where measurement showed them wrong.
- **One obstacle field tested in flight.** The maze was planned but never flown,
  because it does not fit the target's RAM.
- **Wind is a steady force, not turbulence.**

## Reproducing

```bash
c++ -std=c++17 -O2 -Wall -Wextra -Werror -fno-exceptions -fno-rtti \
    -shared -fPIC firmware/*.cpp -o firmware/libpx1.dylib
c++ -std=c++17 -O2 -Wall -Wextra -fno-exceptions -fno-rtti \
    tests/test_all.cpp firmware/mixer.cpp firmware/control.cpp \
    firmware/ahrs.cpp firmware/algo.cpp -o /tmp/t && /tmp/t   # 474 checks
python3 sim/views.py
```

---

# Part 2 - Sensor realism and the error budget

Everything above used perfect sensor values. This section puts a realistic IMU
in front of the firmware: ICM-42688-class figures, each impairment switchable
on its own so its contribution is separable.

| Parameter | Value |
|---|---|
| Gyro resolution | 16-bit over +-2000 deg/s = **61.0 mdeg/s per LSB** |
| Gyro noise | 0.0028 deg/s/rtHz over 500 Hz = **62.6 mdeg/s RMS** |
| Accel resolution | 16-bit over +-16 g = **4.79 mm/s^2 per LSB** |
| Accel noise | 70 ug/rtHz over 500 Hz = **15.3 mm/s^2 RMS** |
| Sample jitter | +-50 us (a late SPI transfer re-reads the previous sample) |
| Constant bias | gyro 0.5 deg/s 1-sigma, accel 20 mm/s^2 1-sigma |

## Error budget

Attitude estimate error vs MuJoCo ground truth, 25 s of hover after settling.
Noise is always on, because no real part has zero noise.

| Case | Attitude RMS | Attitude max | Max xy drift | Contribution |
|---|---|---|---|---|
| Noise only (physical floor) | 0.0060 deg | 0.015 deg | 5.5 mm | - |
| + 16-bit quantisation | 0.0061 deg | 0.018 deg | 5.6 mm | **+0.0002 deg** |
| + sample jitter +-50 us | 0.0095 deg | 0.025 deg | 5.6 mm | **+0.0035 deg** |
| + constant bias | 0.2052 deg | 0.407 deg | 24.6 mm | **+0.1992 deg** |
| All impairments together | 0.1232 deg | 0.197 deg | 24.2 mm | +0.1172 deg |

### What the budget says

1. **Bias dominates by roughly 50x.** Quantisation and jitter are almost free;
   sensor bias is the entire error budget. The useful engineering effort is
   bias estimation and temperature calibration, not resolution or filtering.
2. **16-bit resolution is already far better than needed.** It adds 0.0002 deg.
   A higher-resolution converter would buy nothing here.
3. **Noise makes the bias case *better*, not worse** - 0.1232 deg with all
   impairments against 0.2052 deg for bias alone. The stochastic dither helps
   the Mahony bias integrator converge; a perfectly quiet biased sensor is
   harder to correct than a noisy one.

## Bug 5: the stuck-sensor detector false-positives on a healthy gyro

The supervisor latched `F_IMU` on a perfectly good sensor and landed the
aircraft **before it left the ground**.

A hovering vehicle's true angular rate is far below one gyro LSB
(61 mdeg/s at +-2000 deg/s full scale), so the quantised gyro reports
byte-identical zero on every tick. The detector compared consecutive samples
for equality and reached its 20-tick threshold in 19 ms, on the ground, with
nothing wrong.

This is invisible in a perfect-float simulation. It only appears once finite
resolution is modelled - and it would have grounded a real aircraft.

**Fix:** the real failure being detected is a stalled bus, which freezes *every*
sensor on it, not just one. The detector now requires the gyro **and** the
accelerometer to be frozen together. The accelerometer's noise floor is several
LSB, so it cannot go equally quiet on a healthy system.

| Check | Result |
|---|---|
| Quantised gyro, healthy sensors | **no fault**, hovers at 1.1960 m |
| Real bus freeze (all sensors stuck) | **still caught in 21 ms**, controlled landing |
| Unit tests | 474 checks, 0 failures |

Known residual: with noise switched entirely off, the accelerometer also
quantises to a constant and the detector still false-positives. That case is
unphysical - no real part has zero noise - but the detector does depend on noise
being present, which is a fragility worth stating rather than hiding.

## Still not modelled

- **Position and velocity are still perfect.** Only the IMU was degraded. Real
  GPS or optical flow is far noisier and slower, and would dominate the drift
  numbers above.
- No vibration, no temperature drift, no scale-factor error, no axis
  misalignment, no bus latency beyond the jitter model.

---

# Part 3 - Position sensing, and the limit of having no translational estimator

The IMU was degraded in Part 2; position and velocity were still perfect. This
part replaces them with realistic sources. Three impairments, each separable:
update rate, noise, and latency (the fix describes where the vehicle *was*).

| Preset | Rate | Noise | Lag |
|---|---|---|---|
| VIO / mocap | 100 Hz | 1 cm | 10 ms |
| Optical flow | 50 Hz | 5 cm | 30 ms |
| GPS | 10 Hz | 50 cm | 150 ms |

IMU is realistic (noise + 16-bit + jitter + bias) in every row below.

| Position source | xy RMS | xy max | z mean | State |
|---|---|---|---|---|
| perfect | 2.0 mm | 17 mm | 1.196 m | ok |
| VIO | 5.1 mm | 25 mm | 1.214 m | ok |
| Optical flow | 16.3 mm | 75 mm | 1.221 m | ok |
| **GPS** | **593 mm** | **10.0 m** | 0.877 m | **CRASHED** |

## Which GPS property actually breaks it

One property at a time, everything else perfect:

| Variant | xy max | State |
|---|---|---|
| baseline | 17 mm | ok |
| rate only, 10 Hz | 20 mm | ok |
| noise only, 50 cm | 284 mm | ok |
| **lag only, 150 ms** | **9,829 mm** | ok but unusable |
| rate + noise | 835 mm | ok |
| rate + lag | 10,668 mm | **CRASHED** |
| full GPS | 9,999 mm | **CRASHED** |

**Latency is the whole problem.** A 100x reduction in update rate costs 3 mm.
Half a metre of measurement noise costs 267 mm. 150 ms of latency costs ten
metres and then the aircraft.

That is a phase-margin result, not a noise result: the position loop closes at
roughly 1.1 rad/s, and 150 ms of transport delay removes most of its phase
margin. No amount of filtering or averaging fixes a delay.

## Bug 6: "no new sample" and "sensor lost" shared one branch

The Bug 3 fix zeroed velocity whenever `pos_valid` was false, which is correct
for a genuine dropout. But a 10 Hz GPS has no new fix on 99.9% of ticks at
1 kHz, so the same branch stripped the damping term out of the position loop
on almost every tick and the vehicle fell out of the sky.

**Fix:** three states, not two.
- *valid* - take the measurement
- *stale* (under the 300 ms timeout) - hold the last estimate and coast,
  keeping altitude closed on the rangefinder
- *lost* (past the timeout) - stop pretending to know position, zero velocity,
  latch `kFaultAlt`, descend

Verified: VIO and optical flow now fly; a true dropout is still caught at
301 ms and lands under control.

## The architectural gap this exposes

The firmware has **no translational estimator**. It feeds raw position and
velocity measurements straight into the control loops. That is fine when the
source is fast and current - VIO and optical flow both work - and it fails
completely on anything with transport delay.

A real flight stack solves this by fusing the lagged fix with integrated
accelerometer data, so the controller consumes an estimate propagated to *now*
rather than a measurement from 150 ms ago. The Mahony filter here estimates
attitude only; nothing estimates position or velocity.

**This is the single clearest piece of missing work in the project, and the
measurement above is what justifies building it.**

## Harness bug worth recording

The first run of this sweep reported every realistic sensor crashing. That was
wrong, and it was my test harness: one `Imu` object was reused across four
simulations, and its next-sample timestamp carried over from the previous run,
so on a fresh sim it returned one frozen sample forever. The firmware then
correctly detected a stuck IMU and landed. `Imu.reset()` and `PosSensor.reset()`
now exist. Worth recording because the failure looked exactly like a firmware
bug and was not one.

---

# Part 4 - A translational estimator that did not work, and why

Part 3 showed the controller fails on GPS because of transport delay, and that
the firmware has no translational estimator. So one was built: dead reckoning
on the accelerometer at 1 kHz, corrected by the delayed fix.

The structure is the standard one. A 300-sample ring buffer in `.bss` holds
recent position and velocity. When a fix arrives carrying its own age, the
innovation is computed against the state from **the measurement's own
timestamp**, not the current state, and the correction is applied to the
current state and carried back through the history.

## It lost to doing nothing

Maximum horizontal excursion, realistic IMU throughout, 30 s hover:

| Position source | raw measurement | with estimator |
|---|---|---|
| perfect | 17 mm | 17 mm |
| VIO | 25 mm | 23 mm |
| optical flow | 75 mm | 111 mm |
| GPS | CRASHED | CRASHED |

Gains were first fixed per-fix, which is wrong - the same number means
different things at 10 Hz and 100 Hz. Converting them to time constants and
sweeping:

| tauP | tauV | VIO | optical flow | GPS |
|---|---|---|---|---|
| 0.10 s | 0.06 s | 30 mm | 97 mm | CRASH |
| 0.20 s | 0.12 s | 162 mm | 432 mm | CRASH |
| 0.30 s | 0.20 s | 2,035 mm | CRASH | CRASH |
| 0.50 s | 0.30 s | CRASH | CRASH | CRASH |
| *(raw, for reference)* | | *25 mm* | *75 mm* | *CRASH* |

**The trend is monotonic: the faster the correction, the better the result.**
The limit of that trend is trusting the measurement completely - which is the
raw path. The dead reckoning contributes nothing and adds drift.

## Why

The estimator has **no accelerometer-bias state**. Two unmodelled accelerations
feed straight into the integration:

- accelerometer bias, 20 mm/s^2 1-sigma in the sensor model
- gravity leaking through attitude error: the Part 2 budget put attitude RMS at
  0.12 deg with all impairments, and 9.81 * sin(0.12 deg) = 20 mm/s^2

Together roughly 0.04 m/s^2 of unmodelled acceleration, integrated twice and
never estimated away. Over a 1.5 s correction time constant that is ~45 mm of
position error generated faster than the filter removes it. Shortening the time
constant reduces the drift but also discards the dead reckoning, which is why
the best setting is the one closest to not having the filter at all.

This is the same reason production flight stacks estimate accelerometer bias as
an explicit state rather than treating the accelerometer as truth.

## Status

The estimator is **disabled by default**. The firmware keeps the behaviour that
measurably works. The code is kept because the structure is correct - the
missing piece is a bias state, not a different architecture.

## Three fixes attempted, none worked

Each was the obvious next thing, each was implemented and measured, and none
beat the raw path.

**1. Accelerometer bias as an estimated state.** Driven from the velocity
innovation rotated into the body frame, clamped at 0.6 m/s^2, adapting on a
separate slow time constant. Result: essentially no change (VIO 30 mm with
bias against 30 mm without), and the bias time constant made no difference at
all across 4 s, 12 s and 30 s. Bias was not the limiting factor.

**2. Spreading the correction instead of stepping it.** With a 0.1 s time
constant and fixes every 100 ms the per-fix correction clamps at 0.6, so 0.6 of
a 0.5 m GPS error is a 0.3 m jump in the estimate - a 3 m/s velocity transient
to the controller. The correction is now bled in one tick at a time across the
interval to the next fix. Result: marginally worse (VIO 32 mm against 30 mm).

**3. Re-sweeping the time constants with both of the above.** Same monotonic
trend as before: faster is better, and the best setting is the one closest to
having no filter.

| tauP | tauV | tauB | VIO | optical flow | GPS |
|---|---|---|---|---|---|
| 0.08 s | 0.05 s | 8 s | 30 mm | 87 mm | CRASH |
| 0.10 s | 0.06 s | 12 s | 32 mm | 102 mm | CRASH |
| 0.15 s | 0.10 s | 12 s | 77 mm | 241 mm | CRASH |
| 0.20 s | 0.12 s | 12 s | 170 mm | 444 mm | CRASH |
| *(raw)* | | | *25 mm* | *75 mm* | *CRASH* |

## Where the fault actually is

Measured directly, with the controller flying on perfect sensors so that its
own instability could not contaminate the result, and the estimator running in
parallel on GPS data:

| | RMS error vs truth | max |
|---|---|---|
| Raw GPS fix | 784 mm | 1,785 mm |
| **Estimator output** | **1,054 mm** | **2,310 mm** |

**The estimator is 270 mm RMS worse than the measurement it is correcting
from.** It is degrading the signal, not bridging the delay. That rules out the
controller and the gains: the fault is inside the filter.

Dead reckoning over a 150 ms gap should be excellent - 0.04 m/s^2 of unmodelled
acceleration integrated twice over 150 ms is 0.45 mm, four orders of magnitude
below the error observed. So the integration is not the problem either.

The strongest remaining suspect is the history update. On every fix the
correction is applied to **all** stored samples, including those older than the
measurement being fused. The next innovation is then computed against a past
state that has already absorbed corrections from measurements taken after it -
double counting, growing with every fix. A production filter re-propagates
forward from the measurement time instead of shifting the whole buffer.

## Status

The estimator is **disabled by default**; the firmware keeps the behaviour that
measurably works. The code stays because the surrounding structure is right -
the history buffer, the innovation computed against the measurement's own
timestamp, the bias state, the smoothed correction. The defect is in how the
correction propagates through the history.

## The history fix: real, measured, and not sufficient

The whole-buffer shift was replaced with forward re-propagation. Only samples
at or after the measurement's timestamp are corrected, and a velocity
correction `dv` applied at `t0` moves those samples' position by `dv*(t-t0)` -
a ramp, which is what re-integrating from the corrected state produces, rather
than the constant offset the old code applied.

Measured on the same isolated test (controller on perfect sensors, estimator
running in parallel on GPS):

| | RMS error vs truth |
|---|---|
| Raw GPS fix | 763 mm |
| Estimator, whole-buffer shift | 1,054 mm (**270 mm worse than raw**) |
| Estimator, forward re-propagation | 862 mm (**99 mm worse than raw**) |

The double counting was real and removing it recovered 171 mm. GPS also stopped
crashing outright in several configurations, drifting ~16 m instead.

## And the estimator is accurate - over short windows

With tauP 0.30 s / tauV 0.20 s on VIO, measured over 12 s:

| | |
|---|---|
| Estimator error vs truth | **11.1 mm RMS, 33.8 mm max** |
| Same with the bias state disabled | 11.0 mm RMS, 33.5 mm max |

11 mm against a sensor with 10 mm of noise is the filter working as intended.
It also settles the bias question: the accelerometer-bias state makes no
measurable difference at all, in either direction.

Pure dead reckoning was checked separately and is not the problem either - with
fixes cut off entirely it adds only ~60 mm over 500 ms.

## What is still wrong

Over 30 s rather than 12 s, the closed loop diverges on every sensor:

| Source | raw, xy max | with estimator | estimator error |
|---|---|---|---|
| perfect | 17 mm | CRASHED | 142 mm |
| VIO | 25 mm | CRASHED | 73 mm |
| optical flow | 75 mm | CRASHED | 83 mm |
| GPS | CRASHED | CRASHED | 386 mm |

So the estimator is accurate for the first ten seconds or so and then slowly
destabilises the loop. That is a **slow divergence**, not the delay-handling
fault that Part 4 set out to fix - a different problem, and an unsolved one.
The most likely candidates are the phase lag the filter adds to an already
delay-sensitive loop (Part 3 showed 150 ms of delay costs ten metres), and
feedback between the filter's own correction and the control action, which the
isolated open-loop test cannot show by construction.

## Status

The estimator remains **disabled by default**. The firmware ships the raw path,
which is measurably the best behaviour available today: VIO 25 mm, optical flow
75 mm, GPS unflyable.

What was established:
- the whole-buffer shift was a genuine bug, worth 171 mm, now fixed
- the accelerometer-bias state is not the limiting factor - measured twice
- dead reckoning is not the limiting factor - ~60 mm over 500 ms
- the filter is accurate over short windows (11 mm RMS on VIO)
- something in the closed loop diverges over tens of seconds, and it is not yet
  identified

## Instrumenting the divergence

The bias, innovation and correction were logged across a full run on VIO.
Exactly one quantity grows without bound:

| t | \|bias\| m/s^2 | estimator error | tilt | vehicle drift |
|---|---|---|---|---|
| 5 s | 0.0031 | 3 mm | 0.3 deg | 24 mm |
| 15 s | 0.0088 | 9 mm | 0.8 deg | 96 mm |
| 25 s | 0.0173 | 58 mm | 7.3 deg | 542 mm |
| 35 s | **0.1427** | 119 mm | 20.3 deg | **7,249 mm** |

The estimator's own error stays small the whole way down. The accelerometer
bias ramps continuously and never converges.

The mechanism is clear: the bias update was a pure integrator on the velocity
innovation, so it attributed *all* innovation to sensor bias, including the
part caused by the vehicle genuinely moving differently than predicted. The
bias then feeds back into the predicted acceleration, which produces more
innovation. The clamp was 0.6 m/s^2 - thirty times the 20 mm/s^2 the sensor
model actually has - so nothing stopped it.

**This also corrects an earlier claim in this document.** The measurement that
"the bias state makes no measurable difference" was taken over 12 s, when the
bias was still 0.008. It matters enormously by 35 s. A 12 s window was too
short to see it, and the conclusion drawn from it was wrong.

## Two fixes, and the result that ends the line of work

**Bias clamped to 4 sigma (0.08 m/s^2) and given a 25 s leak**, so only a
persistent innovation can hold it away from zero. The bias now saturates at
the clamp instead of ramping - and the loop still diverges.

**Bias state removed entirely** - and the loop still diverges, identically.

| 45 s runs | VIO | optical flow | GPS |
|---|---|---|---|
| bias on, clamped + leaking | CRASH | CRASH | CRASH |
| bias state removed | CRASH | CRASH | CRASH |
| **raw measurement, no filter** | **30 mm** | **83 mm** | CRASH |

**The bias was not the root cause.** It was a real defect - the ramp is
visible and it is fixed - but removing it changes nothing. The complementary
filter destabilises this control loop over tens of seconds regardless of bias
state, time constants, correction smoothing, or history handling.

## Conclusion

The estimator is accurate open loop - 11 mm RMS on VIO against a sensor with
10 mm of noise - and unstable closed loop. That gap is the whole finding. A
filter that tracks well in isolation can still destroy the system it feeds,
because the loop sees its phase lag, not its RMS error.

Everything a hand-tuned complementary filter offers has now been tried and
measured:

| Attempt | Outcome |
|---|---|
| per-fix gains | meaningless across sensor rates |
| time-constant gains | monotonic - best setting is no filter |
| accelerometer bias state | ramped without bound; fixed; not the cause |
| smoothed correction injection | marginally worse |
| forward re-propagation of history | real bug, worth 171 mm, not sufficient |
| bias clamp matched to physics + leak | bias bounded, loop still diverges |
| bias removed entirely | loop still diverges |

The honest next step is not another gain. It is a filter that carries a
covariance, so it can weigh a measurement against its own confidence and reject
corrections that disagree with its state - which is exactly why PX4 and
ArduPilot both run an EKF here rather than a complementary filter. That is a
substantial piece of work and it is the correct one.

## Status

The estimator is **disabled by default** and the firmware ships the raw path,
which remains the best measured behaviour: VIO 30 mm, optical flow 83 mm, GPS
unflyable. GPS without a translational estimator is an open limitation, stated
rather than hidden.

---

# Part 5 - A Kalman filter, and what it revealed about the controller

Part 4 concluded that the answer was a filter carrying a covariance, so it
could weigh a measurement against its own confidence instead of applying a
fixed gain. That was built.

## The filter

`firmware/kf.hpp` / `kf.cpp`, 188 lines. With a constant-acceleration process
model and no cross-axis terms, a 6-state filter **decouples exactly into three
independent 2-state filters**, so this runs 2x2 maths three times instead of
6x6 once - roughly thirty multiply-accumulates per axis per tick rather than
several hundred. That is the difference between affordable and not at 1 kHz on
a Cortex-M4.

Process noise is measured rather than guessed: 20 mm/s^2 of accelerometer bias
plus 20 mm/s^2 of gravity leaking through the 0.12 deg attitude error from
Part 2. Measurements are gated on normalised innovation squared, which is the
thing the complementary filter structurally could not do.

The delayed fix is handled by computing the innovation against the historical
state and **inflating the measurement noise by how far the vehicle could have
moved during the lag** - the extra uncertainty that delay actually introduces -
rather than correcting the past and re-propagating a covariance history.

## It is exact when the sensor is perfect, and fails when it is not

| Source | raw | complementary | **Kalman** | KF rejections |
|---|---|---|---|---|
| perfect | 17 mm | CRASHED | **17 mm** | 0 |
| VIO | 30 mm | CRASHED | CRASHED | 825 |
| optical flow | 83 mm | CRASHED | CRASHED | 378 |
| GPS | CRASHED | CRASHED | CRASHED | 62 |

The rejection counts diagnose it: 825 rejections out of ~4,500 fixes is a gate
death-spiral. The filter becomes over-confident, real measurements look like
outliers, it coasts, drift grows, the next innovation looks worse still.

Sweeping the two Kalman knobs showed the spiral is not the root cause either:

| sigma_a | gate | VIO | optical flow | GPS |
|---|---|---|---|---|
| 0.06 | 25 | CRASH (825 rej) | CRASH (378) | CRASH (62) |
| 0.50 | 100 | CRASH (165) | CRASH (0) | CRASH (0) |
| 0.50 | none | CRASH (0) | CRASH (0) | CRASH (0) |
| 1.00 | none | 135 mm (0) | CRASH (0) | CRASH (0) |

**With no gate and large process noise the filter still fails** - and a Kalman
filter with very large process noise is approximately a passthrough, which is
why the last row works at all. Smoothing is what breaks it.

## The actual constraint

Every filter tried - fixed-gain, bias-augmented, smoothed, covariance-weighted -
adds phase lag. Part 3 already measured that this loop is extraordinarily
delay-sensitive: 150 ms of transport delay costs ten metres. The position loop
was tuned to a damping ratio near 0.7 at about 1.1 rad/s **against perfect,
zero-lag feedback**, which left it no phase margin for an estimator.

Slowing the loop and re-running with the Kalman filter on:

| kp | kv | VIO | optical flow | GPS |
|---|---|---|---|---|
| 1.3 | 1.6 | CRASH | CRASH | CRASH |
| 0.8 | 1.6 | CRASH | CRASH | CRASH |
| 0.5 | 1.6 | 99 mm | CRASH | CRASH |
| **0.5** | **2.2** | **41 mm** | CRASH | CRASH |
| 0.3 | 2.2 | 53 mm | 11,999 mm | CRASH |
| 0.3 | 3.0 | 64 mm | 278 mm | CRASH |

**The estimator was never the problem.** Reducing the position gain from 1.3 to
0.5 turns every Kalman result from CRASH into a number, with no change to the
filter at all.

## The trade, stated plainly

- A **fast loop with raw measurements** is best where the sensor is fast and
  current: VIO 30 mm, optical flow 83 mm.
- A **slow loop with a Kalman filter** is stable but worse on those same
  sensors: VIO 41 mm.
- **GPS is still unflyable** under every combination tested.

So the filter is not free, and on good sensors it costs more than it earns. The
case for it is GPS, and GPS is not yet solved.

## What this means for the design

The controller and the estimator cannot be tuned independently. The position
loop's bandwidth is a *budget* that the estimator's lag spends, and this
project tuned the loop first, with perfect feedback, and then tried to fit an
estimator into a margin that had already been consumed.

The defensible next step is to design them together: pick the sensor, compute
the lag it imposes, choose the loop bandwidth that leaves adequate phase margin
at that lag, and only then tune the filter. That is a different exercise from
anything attempted so far, and it is the one the measurements point at.

## Status

Default is unchanged: **raw measurements, fast loop**, which remains the best
measured behaviour. The Kalman filter ships as mode 2 and is disabled, with
`kf.hpp` documenting what it costs and when it would pay.

---

# Part 6 - Measuring the loop instead of assuming it

Part 5 concluded that the controller and estimator cannot be tuned
independently, and that loop bandwidth is a budget the estimator's lag spends.
Rather than pick a bandwidth from theory, the loop was measured: a sinusoidal
position setpoint swept from 0.05 to 1.4 Hz, with the amplitude ratio and phase
of the response extracted by correlation (`sim/bode.py`).

## The design was not what the formula said

| | |
|---|---|
| -3 dB bandwidth | 0.42 Hz (2.67 rad/s) |
| **Resonant peak** | **+4.5 dB at 0.25 Hz** |
| Implied damping ratio | **0.30** |
| Phase margin at bandwidth | 28 deg |
| Extra delay that consumes it | 184 ms |

The velocity damping had been set to `kv = 1.6` because
`zeta = kv / (2 sqrt(kp))` gives 0.70. The measured response says 0.30.

The formula treats the position loop as an isolated second-order system. It is
not: the attitude loop at 250 Hz and the rate loop at 1 kHz sit underneath it
and contribute phase lag that the single-loop expression knows nothing about.
Roughly 0.4 of the intended damping was being lost to the cascade.

And 184 ms of remaining delay budget against GPS's 150 ms of transport delay,
before any filter adds its own, is precisely why GPS has failed every test in
Parts 3 through 5. The number that explains four parts of this document was
sitting one frequency sweep away.

## Correcting it

Sweeping `kv` and measuring rather than computing:

| kv | peak | implied zeta | VIO (raw) |
|---|---|---|---|
| **1.6** | **+4.5 dB** | **0.30** | 30 mm |
| 2.4 | -0.1 dB | 0.71 | **23 mm** |
| 3.2 | -0.7 dB | 0.71 | 23 mm |
| 4.0 | -1.4 dB | 0.71 | 24 mm |

`kv = 2.4` is where the peak flattens. Beyond that the response only gets
slower without tracking better.

## Result, with regressions checked

| | before (kv 1.6) | after (kv 2.4) |
|---|---|---|
| Hover hold | +-1.85 mm | **+-0.61 mm** |
| Hover drift | 4.2 mm | 4.3 mm |
| VIO tracking | 30 mm | **23 mm** |
| Optical flow tracking | 83 mm | **38 mm** |
| Wind rejection | 2.0 N (26% of weight) | 2.0 N, unchanged |
| Roll impulse recovery | 30 rad/s | 30 rad/s, unchanged |
| GPS | CRASH | CRASH |

Three times better altitude hold and better than twice the tracking accuracy on
optical flow, from one gain, found by measuring a thing that had been assumed
since Part 1.

## GPS is still unflyable

Removing the resonance did not buy enough delay budget to cover 150 ms of
transport lag. Across Parts 3 to 6 the following have been tried and measured:
raw measurements, a fixed-gain complementary filter, the same with an
accelerometer-bias state, smoothed correction injection, forward
re-propagation of history, a covariance-weighted Kalman filter with innovation
gating, a slowed position loop, and now a correctly damped one. **None of them
make GPS flyable.**

That is stated as a limitation, not hidden. What the evidence now supports is
that a 10 Hz, 150 ms-delayed position source needs the controller designed
around it from the start - the loop bandwidth chosen for that delay before any
gains are picked - rather than a filter retrofitted to a loop that was tuned
against perfect feedback.

## Method note

`sim/bode.py` is the most reusable thing produced in this part. It measures
what the loop actually does instead of what its gains imply, and it took one
sweep to find a 0.4 error in a damping ratio that four parts of debugging had
worked around without identifying.

---

# Part 7 - The attitude estimate is half the truth during manoeuvres

Part 6's sweep was applied to the loops underneath, using a test hook that
drives the attitude loop directly and bypasses the position loop
(`px1_override_tilt`, never used in flight).

## What the sweep found

Commanded pitch against what the vehicle actually does, and against what the
firmware believes it is doing:

| f | true gain | estimated gain | **estimated / true** |
|---|---|---|---|
| 0.2 Hz | 1.529 | 0.770 | **0.503** |
| 0.4 Hz | 0.993 | 0.767 | 0.773 |
| 0.7 Hz | 0.839 | 0.739 | 0.880 |
| 1.0 Hz | 0.749 | 0.696 | 0.929 |
| 2.2 Hz | 0.464 | 0.458 | 0.989 |
| 3.0 Hz | 0.323 | 0.325 | 1.004 |

At 0.2 Hz the aircraft pitches to **1.53x** the commanded angle while the
firmware reports **0.77x**. The estimate is **half the true value**.

The error disappears at high frequency and is worst at low frequency. That is
the signature of **accelerometer coupling**: when a quadrotor tilts it
accelerates horizontally, the accelerometer's apparent gravity tilts with that
acceleration, and the Mahony filter concludes the vehicle is more level than
it is. The slower the manoeuvre, the longer the acceleration persists and the
larger the error.

## The magnitude gate cannot catch this

The filter gates its accelerometer correction on `|a|` between 6.0 and
13.5 m/s^2. In steady tilted flight the specific force **magnitude** stays
near g - it is the **direction** that is wrong. Gating on magnitude is
structurally the wrong test for this failure, and no threshold fixes it.

## And no gain fixes it either

| kKpAcc | est/true @0.2 Hz | hover drift | yaw error |
|---|---|---|---|
| **2.00** (shipping) | 0.503 | **9.2 mm** | **1.00 deg** |
| 1.00 | 0.736 | 42.7 mm | 2.53 deg |
| 0.50 | 0.825 | 299 mm | 6.99 deg |
| 0.20 | crashed | 2,141 mm | 18.24 deg |
| 0.05 | crashed | 32,332 mm | 35.33 deg |

Trusting the accelerometer less recovers the manoeuvre accuracy and destroys
hover and heading, because the gyro alone drifts. This is the fundamental
complementary-filter trade, and both ends of it are unusable. The shipping
value is the right choice among bad options.

## What this explains

A systematically under-reported attitude feeds the position loop, which
commands tilt based on an angle that is wrong by up to 2x during exactly the
slow manoeuvres position control produces. It is very likely a contributor to
the GPS instability of Parts 3 to 6, and it was invisible to every test run so
far because every one of them compared the estimate against the *measurement*
rather than against the truth.

## The correct fix, not implemented

Acceleration compensation. The accelerometer measures specific force
`f = R'(a - g)`. Using it as a gravity reference assumes `a = 0`, which is
false whenever the vehicle is translating. Subtracting an independent estimate
of `a` before the correction removes the coupling at source, which is what the
magnitude gate is a poor proxy for.

The independent estimate has to come from somewhere other than the thrust
command, which is circular. A position/velocity filter would supply it - and
Parts 4 and 5 are the record of that not yet working.

## Method note, against myself

The first run of the `kKpAcc` sweep returned five identical rows. The constant
lives in `px1.hpp`, not `ahrs.cpp`, so the string substitution matched nothing
and every build was the same binary. The sweep reported a clean "no effect"
result that was entirely an artefact. The fix was to assert that the
replacement actually changed the file - the same class of silent no-op that
has now appeared twice in this project.

## The fix: gate on the right observable

Part 7 said the magnitude gate was structurally wrong. The right observable
follows from the airframe: **a quadrotor's thrust acts purely along body z**,
so with no acceleration and no drag the specific force has *no horizontal body
component at all*. Any horizontal component is translation, not tilt - and
feeding it into a gravity-direction correction is exactly the coupling that
halved the attitude estimate.

So the accelerometer correction is now gated on `sqrt(fx^2 + fy^2)` in body
frame rather than on `|f|`.

| gate | est/true @0.2 Hz | @0.7 Hz | hover drift | yaw err | VIO | flow |
|---|---|---|---|---|---|---|
| none (old magnitude gate) | 0.503 | 0.880 | 9.2 mm | 1.000 deg | 23 mm | 37 mm |
| 1.00 m/s^2 | 0.503 | 0.880 | 9.2 mm | 1.000 deg | 23 mm | 37 mm |
| 0.35 m/s^2 | 0.576 | 0.880 | 9.2 mm | 1.000 deg | 23 mm | 37 mm |
| **0.20 m/s^2** | **1.005** | **0.923** | **9.2 mm** | **1.000 deg** | **22 mm** | **36 mm** |
| 0.10 m/s^2 | 1.011 | 0.946 | 9.2 mm | 1.000 deg | 23 mm | 37 mm |

**The attitude error goes from 50% to 0.5%, and nothing else moves.** Unlike
the `kKpAcc` sweep in Part 7 - where every improvement in manoeuvre accuracy
cost hover and heading - this costs nothing, because it is not a trade between
two sensors. It is simply declining to use a signal that never carried attitude
information in the first place.

### Regression, full suite

| | before | after |
|---|---|---|
| Hover | 1.1968 m, +-0.61 mm, 4.3 mm drift | unchanged |
| Roll impulse recovery | 30 rad/s | unchanged |
| Wind rejection | 2.0 N (26% of weight) | unchanged |
| IMU freeze detection | 21 ms | unchanged |
| VIO tracking | 23 mm | **22 mm** |
| Optical flow tracking | 38 mm | **36 mm** |
| GPS | CRASH | CRASH |
| Unit tests | 474 pass | 474 pass |

GPS is unchanged, so the attitude coupling was not its cause - but a 2x error
in the attitude fed to the position loop was worth removing regardless, and it
was found only because Part 6's sweep method was pointed at the inner loops.

---

# Part 8 - GPS, solved by scheduling the loop instead of filtering the sensor

## Parts 4 and 5 were solving the wrong problem

Re-running the Part 3 decomposition against the firmware as it stands after the
Part 6 damping fix:

| | Part 3 (zeta 0.30) | Now (zeta 0.71) |
|---|---|---|
| 150 ms transport lag alone | **9,829 mm** | **20 mm** |

The lag sensitivity that motivated two estimators was mostly a mistuned loop.
A complementary filter and a Kalman filter were both built to compensate for
something a single damping gain largely removed.

## The delay budget, measured

| Condition | Limit |
|---|---|
| Pure transport delay, continuous updates | 150 ms stable, 200 ms marginal, 250 ms crash |
| Update rate alone, zero delay | 5 Hz stable, 2 Hz crash |
| 10 Hz updates plus delay | 100 ms stable, 150 ms crash |

These are consistent: a 10 Hz zero-order hold costs about half a sample, 50 ms.
GPS presents 150 ms of transport delay plus 50 ms of hold, so roughly **200 ms
effective** - sitting exactly on the marginal boundary.

Noise is not the cause. GPS with ten times less noise still crashes; GPS with
no lag flies at 482 mm.

## Lowering the loop gain extends the budget

| kp | kv | GPS | VIO | flow | perfect | delay limit |
|---|---|---|---|---|---|---|
| 1.3 | 2.4 | CRASH | 22 mm | 32 mm | 17 mm | 200 ms |
| 0.9 | 2.4 | CRASH | 27 mm | 38 mm | 23 mm | 200 ms |
| 0.6 | 3.2 | **641 mm** | 38 mm | 44 mm | 28 mm | 250 ms |
| 0.4 | 2.4 | **493 mm** | 43 mm | 52 mm | 36 mm | 250 ms |
| 0.4 | 3.2 | **527 mm** | 46 mm | 48 mm | 33 mm | 300 ms |

GPS becomes flyable at `kp <= 0.6` - the extra 50 to 100 ms of budget is
exactly what it needed. But the same change costs roughly 2x tracking accuracy
on the fast sensors, so **no single fixed tuning is correct for all of them**.

## Scheduling the gain from the reported delay

The driver already tells the firmware how old its fix is. The interval between
fixes supplies the zero-order hold. Both are measured rather than assumed, and
the position loop is scheduled from their sum:

| effective delay | kp | kv |
|---|---|---|
| < 60 ms | 1.3 | 2.4 |
| < 120 ms | 0.9 | 2.4 |
| < 190 ms | 0.6 | 3.2 |
| otherwise | 0.4 | 3.2 |

Thresholds sit one step inside each measured limit, so a sensor is never run at
a gain that was only marginally stable for its delay.

### Result: one firmware, every sensor

| sensor | lag | rate | **scheduled** | best fixed tuning for that sensor |
|---|---|---|---|---|
| perfect | 0 ms | 1000 Hz | **16 mm** | 17 mm |
| VIO | 10 ms | 100 Hz | **22 mm** | 22 mm |
| optical flow | 30 ms | 50 Hz | **36 mm** | 32 mm |
| **GPS** | 150 ms | 10 Hz | **538 mm** | 493 mm |

The scheduled firmware matches the per-sensor optimum to within a few
millimetres everywhere, and **GPS flies for the first time in the project**.
474 unit tests still pass.

## Bug 9: changing a gain by rebuilding the controller

The first implementation assigned `pos_x_ = Pid(kp, ...)`, which constructs a
fresh object and discards the integrator. Because the scheduler runs on every
fix, that wiped the integral state at the sensor's full rate - 1000 times a
second on the perfect sensor. Tracking went from 17 mm to 60 mm.

Fixed with `Pid::setGains`, which changes the coefficients in place, plus an
early return when the gain has not actually changed.

## What this says about the whole exercise

Eight parts were spent trying to fix a sensor problem that was a control
problem. The sequence was: blame the sensor, build a filter, blame the filter,
build a better filter, measure the loop, find the loop was wrong. The
measurement that mattered - a frequency sweep - took one afternoon and could
have been done first.

The lesson is specific and worth keeping: **measure the plant before
compensating for it.** Two estimators, roughly 400 lines, were written to
compensate for a damping ratio that was 0.30 instead of 0.70.

---

# Part 9 - It does not fit, and then it does

The firmware was cross-compiled for an STM32F407VG with a hand-written linker
script and startup (`target/stm32f407/`), GCC 14.3 for Cortex-M4F,
`-Os -fno-exceptions -fno-rtti -fno-threadsafe-statics --gc-sections`.

## First attempt: SRAM overflowed by 34,136 bytes

The link failed. Measuring every static object:

| object | size |
|---|---|
| **Planner** (node pool + hash + heap) | **131,088 B (128.0 KB)** |
| of which `MinHeap<kMaxNodes*2>` | **65,544 B (64.0 KB)** |
| FlightController | 15,048 B |
| of which PosEstimator | 7,280 B |
| of which Kf3 | 7,276 B |
| OccupancyGrid | 8,192 B |
| Planner::Plan | 1,552 B |
| **total** | **155,880 B (152.2 KB) of 128 KB** |

The planner alone was the entire SRAM of the part, and half of the planner was
a priority queue sized at twice the node pool for no measured reason.

**This is what a cross-compile is for.** Every host test passed. The host has
gigabytes; nothing in simulation can notice that a design does not fit a part.

## Two fixes, both justified by earlier measurements

**The heap was sized at `kMaxNodes * 2`.** It holds at most one entry per
generated node plus re-pushes on cost improvement, and the measured worst case
(serpentine maze, Part 4) generated 2,235 against a 4,096 pool. Resized to
`kMaxNodes`: **32 KB saved**. Overflow is still bounded - `push()` returns
false and the plan reports `HeapExhausted` rather than corrupting memory.

**The complementary filter was dead weight.** It is disabled by default and
measured worse than the raw measurement on every sensor (Part 4), and its
history buffer costs 7.1 KB. It is now behind `PX1_WITH_POSEST`, kept for host
A/B comparison and not built into the target: **7.1 KB saved**.

## Target footprint

| | | |
|---|---|---|
| FLASH | **15,836 B** of 1,048,576 | **1.51%** |
| SRAM | **125,160 B** of 131,072 | **95.5%** |
| free SRAM | 5,912 B | |
| Deepest stack frame | 1,640 B, `Planner::shortcut` | its 128-waypoint local |
| Dynamic allocation in the binary | **none** | verified with `nm`, `_sbrk` stubbed to fail |

Sections: `.text` 15,768 B, `.bss` 114,308 B, `.data` 1,636 B,
`._stack` 8,192 B, `._stack_guard` 1,024 B, `.isr_vector` 64 B.

**Flash is not the constraint; RAM is, by a factor of sixty.** The firmware
uses 1.5% of the available flash and 95.5% of the available SRAM, and all of
that imbalance is the A* node pool. A linker `ASSERT` now fails the build
rather than letting a future change discover this at runtime.

95.5% is uncomfortably tight and is stated as such. Any additional buffer -
a DMA sensor ring, a telemetry queue - does not fit without reducing the
planner, which Part 4 showed cannot shrink below 4,096 nodes and still plan
around a single obstacle on this map. The honest conclusion is that **this
firmware wants a part with more SRAM, not more flash**, and the F407 is a
marginal fit rather than a comfortable one.

## Regression

| | |
|---|---|
| Unit tests | 474 checks, 0 failures |
| perfect / VIO / optical flow / GPS | 16 / 22 / 36 / 538 mm, all unchanged |
| Planner, empty map | Ok, 25 expanded, 372 generated |
| Planner, wall with gap | Ok, 1,249 expanded, 2,235 generated |
| Planner, serpentine maze | PoolExhausted - unchanged, still beyond this part |

## Bug 10: the Makefile had no header dependencies

After editing two headers the link failed with a byte-identical overflow. The
Makefile listed no header prerequisites, so changing a `.hpp` relinked stale
objects and the size figures described the previous build. Fixed with
`-MMD -MP` and `-include $(OBJS:.o=.d)`.

This is the third silent no-op in this project - after the `cd` short-circuit
and the string substitution that matched nothing. All three produced
*plausible* output that was simply from the wrong inputs.

## What GCC caught that clang did not

`-Werror=misleading-indentation` rejected three lines of the form
`if (a) x; if (b) y;` where the second statement reads as though guarded by
the first. Clang had compiled them silently for the whole project. Building
for a second toolchain is worth doing for this alone.

---

# Part 10 - Hardware-in-the-loop, everything except the hardware

MuJoCo runs the physics on the host; the firmware runs on the other side of a
link and never knows the difference. One framed exchange per control tick.

```
   host (MuJoCo)                         target
   ------------                          ------
   read sensors from sim  ---- REQ ---->  px1_tick()
   step physics 2x 0.5ms  <--- RSP -----  4 thrusts + cycle count
```

## What was built

| file | |
|---|---|
| `hil/PROTOCOL.md` | framing, payload layout, CRC, timing budget |
| `hil/crc16.h` | CRC-16/CCITT shared **verbatim** by host and target, so a framing bug cannot hide behind two implementations |
| `hil/hil_target.cpp` | the only code that knows a host exists; 4 porting hooks are the entire board-specific surface |
| `hil/hil_posix.cpp` | those 4 hooks over stdin/stdout, for validation without a board |
| `hil/hil_host.py` | host side; talks to a serial port or a subprocess identically |
| `hil/run_hil.py` | flies the MuJoCo model with the firmware behind the link |

`hil_target.cpp` compiles clean for both the host and Cortex-M4 at
`-Wall -Wextra -Werror`.

## Validated without hardware

Running the **same** `hil_target.cpp` that will run on a board, as a subprocess
over pipes:

| | |
|---|---|
| Protocol round-trip | 2,000 frames, **zero CRC or framing errors** |
| Closed-loop flight through the link | 12,000 frames, **0 faults** |
| Altitude | 1.1989 m, +-1.82 mm |
| Horizontal drift | 4.3 mm |

The first protocol test produced `mode 5, fault 2` - FAILSAFE, IMU. That was
correct: the test sent a byte-identical sensor frame every tick, and the
stuck-sensor detector fired exactly as designed. Useful confirmation that the
real firmware was executing rather than a stub.

## Bug 11: a one-byte buffer overrun in my own protocol

The target declared `kReqPayload = 76` and then read `p[76]` for `pos_valid` -
one byte past the declared payload. The payload is 19 float32 (76 bytes) plus
one uint8, so the length is **77**. Caught by writing the host encoder against
the spec and finding the two disagreed; fixed in the target, the spec and the
host together.

Worth noting what did *not* catch it: the target compiled clean under two
toolchains at `-Werror`, because the overrun is into a buffer that is large
enough by accident.

## What this proves, and what it does not

**Proves:** the firmware runs as a separate program behind a framed link and
closes the loop through it; the protocol is correct end to end; the porting
surface is four functions.

**Does not prove:** anything about silicon. No board was connected. The cycle
counts are host nanoseconds, and `run_hil.py` says so rather than reporting
them as chip cycles.

## What remains

Implement `hil_uart_init`, `hil_uart_read`, `hil_uart_write` and `hil_cycles`
for a specific board, flash it, and run:

```
python3 hil/run_hil.py --port /dev/cu.usbmodemXXXX
```

That prints real cycles per tick. Everything above it is already tested.

**Blocked on:** a dev board connected to this machine, and a toolchain for it.
Neither is present - no serial device is attached, and no ESP-IDF, PlatformIO,
arduino-cli, openocd or st-flash is installed. The ARM cross-compiler is, so
an STM32 board is the shorter path from here than an ESP32.

## Board hooks written, image built, nothing flashed

The four porting hooks are implemented for an STM32F407VG in
`hil/board_stm32f407.c`: HSE 8 MHz through the PLL to 168 MHz, USART2 on
PA2/PA3 at AF7, blocking byte read and write, and `DWT_CYCCNT` for the cycle
count.

`make -f Makefile.arm hil` builds the complete image:

| | | |
|---|---|---|
| FLASH | 17,920 B of 1,048,576 | 1.71% |
| SRAM | 125,244 B of 131,072 | 95.6% |

**This code has never executed.** It is written from RM0090 against a board
that does not exist yet. Every register value is traceable to the reference
manual, and none of it is verified. Two things are already flagged in the
source as the likely first problems:

- **Baud rate error.** At 168 MHz, APB1 is 42 MHz, so 921,600 baud gives
  USARTDIV 2.848 and a 0.6% error. That is inside what a UART tolerates but
  not comfortably; 460,800 divides to 5.697 for a 0.03% error and is the safer
  first bring-up.
- **Flash wait states before the clock, not after.** 168 MHz at 3.3 V needs
  five wait states, and raising the clock first is a hang rather than an
  error. The ordering in `clock_168mhz` is deliberate.

## State of the HIL work

| | |
|---|---|
| Protocol, framing, CRC | written, validated over pipes, 2,000 frames clean |
| Target loop | written, compiles for host and Cortex-M4 |
| Host side | written, flies the model through the link, 12,000 frames |
| Board hooks | **written, compile, never executed** |
| Firmware image | **links, fits, never flashed** |
| A board | **does not exist** |

Everything that can be done without hardware is done. What remains is to
connect an STM32F407G-DISC1, install a flashing tool (`st-flash` or
`openocd`), and run:

```
make -f Makefile.arm hil
st-flash write build/arm/px1_hil.bin 0x8000000
python3 hil/run_hil.py --port /dev/cu.usbmodemXXXX
```

The last line prints real cycles per tick. Until it does, every timing figure
in this document is host-measured and scaled.
