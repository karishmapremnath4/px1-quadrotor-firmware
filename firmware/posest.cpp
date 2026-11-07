#include "posest.hpp"

namespace px1 {

void PosEstimator::reset()
{
    head_ = 0; filled_ = 0;
    pos_ = Vec3{}; vel_ = Vec3{}; bias_ = Vec3{};
}

void PosEstimator::predict(const Vec3& a_body, const Quat& q, float dt)
{
    // rotate specific force into world, then remove the gravity reaction:
    // at rest the accelerometer reads +g along body z and true acceleration
    // is zero, so a_world = R*a_spec + (0,0,-g).
    const float w=q.w, x=q.x, y=q.y, z=q.z;
    const Vec3 a = a_body - bias_;          // remove the estimated sensor bias
    const Vec3 a_world{
        (1-2*(y*y+z*z))*a.x + 2*(x*y - w*z)*a.y + 2*(x*z + w*y)*a.z,
        2*(x*y + w*z)*a.x + (1-2*(x*x+z*z))*a.y + 2*(y*z - w*x)*a.z,
        2*(x*z - w*y)*a.x + 2*(y*z + w*x)*a.y + (1-2*(x*x+y*y))*a.z - kG
    };

    vel_ = vel_ + a_world * dt;
    pos_ = pos_ + vel_ * dt;


    hist_[head_] = Sample{pos_, vel_};
    head_ = (head_ + 1) % kHist;
    if (filled_ < kHist) ++filled_;
}

void PosEstimator::fuse(const Vec3& pos_meas, const Vec3& vel_meas,
                        float lag_ms, float dt_fix_s, const Quat& q)
{
    if (filled_ < 2) {            // nothing integrated yet: adopt the fix
        pos_ = pos_meas; vel_ = vel_meas;
        return;
    }

    // walk back lag_ms worth of 1 kHz samples, clamped to what we hold
    int back = static_cast<int>(lag_ms + 0.5f);
    if (back < 0)            back = 0;
    if (back > filled_ - 1)  back = filled_ - 1;
    int idx = head_ - 1 - back;
    while (idx < 0) idx += kHist;
    const Sample& then = hist_[idx];

    // innovation is measured against the state at the MEASUREMENT's time,
    // not the current state - that is the whole point of the history
    const Vec3 ep = pos_meas - then.p;
    const Vec3 ev = vel_meas - then.v;

    // tau -> per-fix fraction, clamped so a long gap cannot overshoot
    if (dt_fix_s < 1e-4f) dt_fix_s = 1e-4f;
    float ap = dt_fix_s / kTauP; if (ap > 0.6f) ap = 0.6f;
    float av = dt_fix_s / kTauV; if (av > 0.6f) av = 0.6f;

    inno_p_ = ep; inno_v_ = ev;
    const Vec3 dp = ep * ap;
    const Vec3 dv = ep * (kKvp * ap) + ev * av;
    corr_p_ = dp;

    // Re-propagate forward from the fuse point.
    //
    // The previous version shifted every stored sample by the correction,
    // including samples OLDER than the measurement being fused. The next
    // innovation was then computed against a past state that had already
    // absorbed corrections from measurements taken after it - double counting
    // that compounded on every fix, and made the estimator worse than the raw
    // measurement (1054 mm RMS against 784 mm, docs/RESULTS.md Part 4).
    //
    // Only states at or after the measurement's timestamp are affected by it.
    // A velocity correction dv applied at t0 also moves position by dv*(t-t0),
    // so the forward samples get a ramp, not a constant offset - which is what
    // re-integrating from the corrected state would produce.
    const float dt = 0.001f;                       // history is sampled at 1 kHz
    for (int k = 0; k <= back; ++k) {
        int j = idx + k;
        while (j >= kHist) j -= kHist;
        hist_[j].p = hist_[j].p + dp + dv * (static_cast<float>(k) * dt);
        hist_[j].v = hist_[j].v + dv;
    }

    // and the live state, which is `back` ticks past the fuse point
    pos_ = pos_ + dp + dv * (static_cast<float>(back) * dt);
    vel_ = vel_ + dv;

    // Drive the bias from the VELOCITY innovation, which is the direct
    // signature of an acceleration error: a constant unmodelled acceleration
    // shows up first as velocity drift. Rotate it back into the body frame,
    // where the bias actually lives, and subtract - if the estimate is moving
    // faster than measured, the assumed acceleration was too high.
    const float ab = dt_fix_s / kTauB;
    const float w=q.w, x=q.x, y=q.y, z=q.z;
    const Vec3 ev_body{                                   // R^T * ev
        (1-2*(y*y+z*z))*ev.x + 2*(x*y + w*z)*ev.y + 2*(x*z - w*y)*ev.z,
        2*(x*y - w*z)*ev.x + (1-2*(x*x+z*z))*ev.y + 2*(y*z + w*x)*ev.z,
        2*(x*z + w*y)*ev.x + 2*(y*z - w*x)*ev.y + (1-2*(x*x+y*y))*ev.z
    };
    bias_ = bias_ - ev_body * ab;
    bias_ = bias_ * (1.0f - dt_fix_s / kTauBLeak);     // leak toward zero
    const float c = kBiasMax;
    if (bias_.x >  c) bias_.x =  c;
    if (bias_.x < -c) bias_.x = -c;
    if (bias_.y >  c) bias_.y =  c;
    if (bias_.y < -c) bias_.y = -c;
    if (bias_.z >  c) bias_.z =  c;
    if (bias_.z < -c) bias_.z = -c;

    // carry the same shift through the history so the next innovation is not
    // recomputed against an uncorrected past
    for (int i = 0; i < filled_; ++i) {
        hist_[i].p = hist_[i].p + dp;
        hist_[i].v = hist_[i].v + dv;
    }
}

} // namespace px1
