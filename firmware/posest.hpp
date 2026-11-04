// Translational estimator: position and velocity from accelerometer dead
// reckoning, corrected by a delayed position fix.
//
// Why this exists: measurement showed the control loop tolerates a 100x drop in
// fix rate (3 mm) and half a metre of noise (267 mm), but 150 ms of transport
// delay costs ten metres and the aircraft. Delay cannot be filtered out - the
// only fix is to stop feeding stale measurements to the controller.
//
// The fix describes where the vehicle WAS. Comparing it against where the
// vehicle is NOW manufactures an error that never existed and drives the loop
// unstable. So the estimator keeps a short history, computes the innovation
// against the state from the measurement's own timestamp, and applies the
// correction to the current state. This is what a production flight stack does
// with a ring buffer; here the buffer is fixed size and lives in .bss.
#pragma once
#include "types.hpp"

namespace px1 {

class PosEstimator {
public:
    // 300 ms of history at 1 kHz. Sized to cover the worst fix delay we intend
    // to support; a delay longer than this degrades to a zero-lag correction.
    static constexpr int kHist = 300;

    void reset();

    // 1 kHz: propagate on specific force (body frame) and attitude
    void predict(const Vec3& accel_body, const Quat& q, float dt);

    // called when a fix arrives; lag_ms is how old the measurement is
    // dt_fix_s is the interval since the previous fix, used to turn the time
    // constants above into this fix's correction fraction.
    void fuse(const Vec3& pos_meas, const Vec3& vel_meas, float lag_ms,
              float dt_fix_s, const Quat& q);

    const Vec3& pos()  const { return pos_; }
    const Vec3& vel()  const { return vel_; }
    const Vec3& bias() const { return bias_; }
    bool  ready()      const { return filled_ >= 2; }

    // diagnostics: the most recent innovation and the correction it produced
    const Vec3& lastInnovP() const { return inno_p_; }
    const Vec3& lastInnovV() const { return inno_v_; }
    const Vec3& lastCorrP()  const { return corr_p_; }

    // Gains are TIME CONSTANTS, not per-fix fractions. A fixed per-fix gain is
    // wrong because the same number means different things at 10 Hz and
    // 100 Hz: 0.45 per fix is a 0.2 s time constant on GPS, which makes the
    // filter chase measurement noise instead of the trajectory. Converting
    // tau into a per-fix alpha using the measured fix interval makes the
    // behaviour identical across sensors.
    static constexpr float kTauP = 0.30f;  // s, position innovation
    static constexpr float kTauV = 0.20f;  // s, velocity innovation
    static constexpr float kKvp  = 0.25f; // position innovation -> velocity, per tau
    // Accelerometer bias is the state whose absence made the first version of
    // this filter lose to using the measurement directly: 20 mm/s^2 of sensor
    // bias plus 20 mm/s^2 of gravity leaking through attitude error integrate
    // twice and never go away. It is corrected far more slowly than position,
    // because it is a physical property of the sensor, not of the trajectory.
    static constexpr float kTauB   = 12.0f;  // s, bias adaptation
    // Clamp matched to the PHYSICAL bias, not to a round number. The sensor
    // model has 20 mm/s^2 1-sigma, so 0.08 is 4 sigma; the previous 0.6 was
    // 30x the real thing and let the estimate ramp to 0.14 m/s^2 over 35 s.
    static constexpr float kBiasMax = 0.08f;
    // A velocity innovation can come from sensor bias OR from the vehicle
    // genuinely moving differently than predicted. A pure integrator attributes
    // all of it to bias, so it ramps without bound and feeds back into the
    // predicted acceleration - the measured divergence. The leak makes the
    // bias forget: only a PERSISTENT innovation can hold it away from zero,
    // which is what a real constant bias produces and a transient does not.
    static constexpr float kTauBLeak = 25.0f;   // s

private:
    struct Sample { Vec3 p, v; };
    Sample hist_[kHist]{};
    int    head_{0};
    int    filled_{0};
    Vec3   pos_{}, vel_{}, bias_{};
    Vec3   inno_p_{}, inno_v_{}, corr_p_{};   // diagnostics only

};

} // namespace px1
