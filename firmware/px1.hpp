// PX-1 flight controller - embedded C++17.
//
// Built to the constraints a flight controller actually runs under:
//   -fno-exceptions  -fno-rtti  no heap  no recursion  no virtual dispatch
// C++ earns its place here in three ways and no others:
//   1. Vec3/Quat operators, so the attitude maths reads like the maths.
//   2. constexpr geometry, so the mixer matrix is folded at compile time
//      instead of recomputed every millisecond.
//   3. Composable loop objects, so each PID owns its own state and cannot
//      be accidentally shared between axes - a real bug class in C versions.
#pragma once
#include <cstdint>
#include <cmath>
#include "types.hpp"
// The complementary position filter is kept for reference but is not built
// into the target: it is disabled by default and measured worse than using
// the raw measurement on every sensor (docs/RESULTS.md Part 4), and its
// history buffer costs 7.1 KB of a 128 KB part. Define PX1_WITH_POSEST to
// compile it back in for host A/B comparison.
#ifdef PX1_WITH_POSEST
#include "posest.hpp"
#endif
#include "kf.hpp"

namespace px1 {

// ---------- what the drivers hand up ----------
struct SensorFrame {
    Vec3  gyro, accel, mag;
    float agl{};
    Vec3  pos, vel;
    bool  pos_valid{false};
    // How old this fix is, in milliseconds. A driver knows its own pipeline
    // delay; the estimator needs it to compute the innovation against the
    // right point in history.
    float pos_lag_ms{0.0f};
    // The driver also knows its own accuracy. A filter that is told how good
    // the measurement is can weigh it; one that is not has to guess.
    float pos_sigma_m{0.05f};
    float pos_sigma_v{0.05f};
};

struct State {
    Quat q;
    Vec3 rpy, rate, gyro_bias, pos, vel;
    float agl{};
};

enum class Mode : std::uint8_t {
    Disarmed = 0, Takeoff, Hover, Mission, Land, Failsafe
};

enum Fault : std::uint16_t {
    kFaultNone = 0, kFaultTilt = 1, kFaultImu = 2,
    kFaultAlt = 4, kFaultSat = 8, kFaultDeadline = 16
};

// ---------- one PID axis ----------
// Deliberately a value type with no pointers: each axis owns its integrator,
// so two axes can never alias each other's state.
class Pid {
public:
    constexpr Pid() = default;
    constexpr Pid(float kp, float ki, float kd, float ilim, float olim)
        : kp_(kp), ki_(ki), kd_(kd), ilim_(ilim), olim_(olim) {}

    float step(float err, float dt);
    void  reset() { i_ = 0; prev_ = 0; has_prev_ = false; }
    // Change gains WITHOUT discarding the integrator. Rebuilding the object
    // instead wipes the integral state, and when the scheduler runs on every
    // fix that means wiping it at the sensor's full rate.
    void  setGains(float kp, float kd) { kp_ = kp; kd_ = kd; }
    float kp() const { return kp_; }

private:
    float kp_{}, ki_{}, kd_{}, ilim_{}, olim_{};
    float i_{}, prev_{};
    bool  has_prev_{false};
};

// ---------- attitude estimator ----------
// Mahony complementary filter on SO(3). Chosen over an EKF on purpose: it is
// what small flight controllers actually run, costs ~40 flops, and has no
// matrix inverse to blow a 1 ms budget. The integral term estimates gyro
// bias, which is the thing that otherwise makes attitude drift.
class Ahrs {
public:
    void update(const SensorFrame& s, float dt, State& st);
private:
    static constexpr float kKpAcc = 2.0f, kKiAcc = 0.05f, kKpMag = 0.8f;
    // Horizontal specific force above this is translation, not tilt.
    static constexpr float kHorizGate = 0.20f;   // m/s^2
    static constexpr float kBiasMax = 0.10f;   // rad/s
};

// ---------- mixer ----------
// Geometry (body: +x forward, +y left), rotor i at (x_i, y_i):
//   r1(-L,-L)  r2(+L,-L)  r3(-L,+L)  r4(+L,+L)
// Thrust T_i along +z gives torque r x F = (y_i T_i, -x_i T_i, 0); rotor drag
// adds +-K T_i about z. The four rows are orthogonal, so the inverse is exact.
class Mixer {
public:
    struct Result { float thrust[kRotors]; bool saturated; };
    static Result solve(float collective, float tx, float ty, float tz);

    // sign patterns, folded at compile time
    static constexpr float kRoll [kRotors] = {-1.f, -1.f, +1.f, +1.f};
    static constexpr float kPitch[kRotors] = {+1.f, -1.f, +1.f, -1.f};
    static constexpr float kYaw  [kRotors] = {-1.f, +1.f, +1.f, -1.f};
};

// ---------- cascaded controller ----------
class Controller {
public:
    Controller();
    void reset();
    // Schedule the position loop from the delay its feedback actually carries.
    // Measured delay budget (docs/RESULTS.md Part 8):
    //   kp 1.3 -> 200 ms,  kp 0.6 -> 250 ms,  kp 0.4 (kv 3.2) -> 300 ms
    // A fast sensor should get the fast loop; a slow one needs the margin more
    // than it needs the bandwidth.
    void scheduleForDelay(float effective_delay_ms);
    void position (const State& st, Vec3 sp, float dt);   //  50 Hz
    void attitude (const State& st, float yaw_sp, float dt); // 250 Hz
    Mixer::Result rate(const State& st, float dt);        // 1000 Hz
    float collective() const { return thrust_sp_; }

    // Test hook: drive the attitude loop directly, bypassing the position
    // loop, so the inner loops can be swept independently. Not used in flight.
    void overrideTilt(float roll, float pitch) {
        tilt_override_ = true; tilt_r_ = roll; tilt_p_ = pitch;
    }
    void clearOverride() { tilt_override_ = false; }
    bool tiltOverridden() const { return tilt_override_; }
    Vec3  tiltSetpoint() const { return {tilt_r_, tilt_p_, 0}; }

private:
    Pid  rate_r_, rate_p_, rate_y_;
    Pid  att_r_,  att_p_,  att_y_;
    Pid  pos_x_,  pos_y_,  pos_z_;
    float kv_xy_{2.4f};
    Vec3  rate_sp_{};
    float tilt_r_{}, tilt_p_{}, thrust_sp_{kMass * kG};
    bool  tilt_override_{false};
    static constexpr float kTiltMax = 0.40f;   // ~23 deg
};

// ---------- top level ----------
class FlightController {
public:
    struct Output {
        Mode  mode{Mode::Disarmed};
        std::uint16_t faults{kFaultNone};
        bool  armed{false};
        Vec3  sp_pos{};
        float sp_yaw{};
        float thrust[kRotors]{};
        std::uint16_t sat_count{};
    };

    FlightController();
    void arm();
    // Dead-reckon position between fixes and correct against the delayed
    // measurement. Off reproduces the raw-measurement behaviour measured in
    // Part 3 of docs/RESULTS.md.
    // Default OFF. Measured: with no accelerometer-bias state the dead
    // reckoning drifts faster than the correction removes it, so enabling
    // this is worse than using the measurement directly at every sensor
    // tested. See docs/RESULTS.md Part 4. Kept because the structure -
    // history buffer, innovation against the measurement's own timestamp -
    // is right; only the missing bias state makes it lose.
    // 0 = raw measurements (ships today), 1 = complementary filter
    // (Part 4: unstable), 2 = Kalman filter with covariance.
    void setEstimator(int mode) { est_mode_ = mode; }
    void setWaypoint(float x, float y, float z, float yaw);
    void land() { if (out_.armed) out_.mode = Mode::Land; }
    // One 1 kHz tick. Slower loops run on integer subdivisions of this tick,
    // so there is exactly one time base and no drift between loops.
    const Output& tick(const SensorFrame& s);
    const State&  state() const { return st_; }
    const Controller& controller() const { return ctl_; }   // instrumentation only
    Controller& controllerMut() { return ctl_; }            // test hooks only
#ifdef PX1_WITH_POSEST
    const PosEstimator& estimator() const { return est_; }  // instrumentation only
#endif
    const Kf3& kf() const { return kf_; }                   // instrumentation only

private:
    void checkFaults(const SensorFrame& s);

    static constexpr int kDivAtt = kHzRate / kHzAtt;   // 4
    static constexpr int kDivPos = kHzRate / kHzPos;   // 20
    static constexpr int kDivNav = kHzRate / kHzNav;   // 100
    static constexpr float kTiltLimit  = 1.0471976f;   // 60 deg
    static constexpr std::uint32_t kImuStaleTicks = 20;
    static constexpr std::uint16_t kSatLimit      = 200;
    // A lost position fix is survivable for a moment - attitude and altitude
    // are still observable - but not indefinitely. 300 ms, then land.
    static constexpr std::uint32_t kPosStaleTicks = 300;

    State  st_{};
    Output out_{};
#ifdef PX1_WITH_POSEST
    PosEstimator est_{};
#endif
    Kf3    kf_{};
    int    est_mode_{0};
    Controller ctl_{};
    Ahrs   ahrs_{};
    std::uint32_t tick_{}, imu_stale_{}, pos_stale_{}, fix_gap_{};
    Vec3   last_gyro_{}, last_accel_{};
};

} // namespace px1
