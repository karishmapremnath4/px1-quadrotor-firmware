// Position/velocity Kalman filter.
//
// Why this exists: Part 4 of docs/RESULTS.md established that a fixed-gain
// complementary filter destabilises this control loop over tens of seconds,
// regardless of gains, bias state, correction smoothing, or history handling.
// A fixed gain cannot tell a trustworthy measurement from a bad one. This
// filter carries a covariance, so the gain is computed from how confident the
// estimate is relative to the measurement, every time.
//
// The axes decouple. With a constant-acceleration process model and no
// cross-axis terms, a 6-state filter is exactly three independent 2-state
// filters, so this runs 2x2 maths three times instead of 6x6 once - about
// thirty multiply-accumulates per axis per tick rather than several hundred.
// That is the difference between affordable and not at 1 kHz on a Cortex-M4.
#pragma once
#include "types.hpp"

namespace px1 {

// One axis: state [position, velocity], symmetric 2x2 covariance.
struct Axis1D {
    float p{0.0f}, v{0.0f};
    float P00{1.0f}, P01{0.0f}, P11{1.0f};

    void predict(float accel, float dt, float sigma_a);
    // returns the normalised innovation squared, for gating
    float update(float z, float R, bool measure_velocity);
};

class Kf3 {
public:
    static constexpr int kHist = 300;          // 300 ms at 1 kHz

    void reset();
    void predict(const Vec3& accel_body, const Quat& q, float dt);
    // lag_ms: how old the fix is. sigma_m / sigma_v: measurement 1-sigma.
    void fuse(const Vec3& pos_meas, const Vec3& vel_meas,
              float lag_ms, float sigma_m, float sigma_v);

    Vec3 pos() const { return {ax_.p, ay_.p, az_.p}; }
    Vec3 vel() const { return {ax_.v, ay_.v, az_.v}; }
    bool ready() const { return filled_ >= 2; }
    float lastNis() const { return nis_; }
    std::uint32_t rejected() const { return rejected_; }

    // Process noise: how much acceleration the model does NOT know about.
    // Measured, not guessed: 20 mm/s^2 of accelerometer bias plus 20 mm/s^2 of
    // gravity leaking through 0.12 deg of attitude error (Part 2), so ~0.04,
    // rounded up for unmodelled aerodynamics.
    static constexpr float kSigmaA = 0.06f;    // m/s^2

    // A measurement whose normalised innovation squared exceeds this is
    // rejected. This is the thing the complementary filter could not do: a fix
    // that disagrees with the state by far more than both uncertainties allow
    // is more likely wrong than the state is.
    static constexpr float kNisGate = 25.0f;   // ~5 sigma per axis

private:
    struct Sample { Vec3 p, v; };
    Axis1D ax_, ay_, az_;
    Sample hist_[kHist]{};
    int    head_{0}, filled_{0};
    float  nis_{0.0f};
    std::uint32_t rejected_{0};
};

} // namespace px1
