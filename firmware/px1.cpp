#include "px1.hpp"
namespace px1 {

FlightController::FlightController() { out_.sp_pos = {0.0f, 0.0f, 1.2f}; }

void FlightController::arm()
{
    if (out_.mode != Mode::Disarmed) return;
    if (out_.faults != kFaultNone)   return;   // never arm with a latched fault
    ctl_.reset();
#ifdef PX1_WITH_POSEST
    est_.reset();
#endif
    kf_.reset();
    out_.armed = true;
    out_.mode  = Mode::Takeoff;
}

void FlightController::setWaypoint(float x, float y, float z, float yaw)
{
    out_.sp_pos = {x, y, z};
    out_.sp_yaw = yaw;
    if (out_.mode == Mode::Hover) out_.mode = Mode::Mission;
}

void FlightController::checkFaults(const SensorFrame& s)
{
    // A stuck IMU is the signature to catch, not an out-of-range value: a
    // frozen SPI bus keeps returning the last sample, which looks perfectly
    // plausible to every range check.
    //
    // It must test the gyro AND the accelerometer together. Testing the gyro
    // alone false-positives on a healthy sensor: a hovering vehicle's true
    // angular rate sits below one gyro LSB (61 mdeg/s on an ICM-42688 at
    // +-2000 deg/s), so a perfectly good gyro reports byte-identical zero every
    // tick and the fault latched on the ground before takeoff. The accelerometer
    // cannot go equally quiet - its noise floor is several LSB - so requiring
    // both to freeze matches the real failure, which is the whole bus stalling.
    if (s.gyro == last_gyro_ && s.accel == last_accel_) {
        if (++imu_stale_ > kImuStaleTicks) out_.faults |= kFaultImu;
    } else {
        imu_stale_ = 0;
    }
    last_gyro_  = s.gyro;
    last_accel_ = s.accel;

    const float tilt = std::acos(std::cos(st_.rpy.x) * std::cos(st_.rpy.y));
    if (tilt > kTiltLimit)             out_.faults |= kFaultTilt;
    if (out_.sat_count > kSatLimit)    out_.faults |= kFaultSat;
    if (pos_stale_ > kPosStaleTicks)   out_.faults |= kFaultAlt;

    if (out_.faults != kFaultNone && out_.mode != Mode::Disarmed)
        out_.mode = Mode::Failsafe;
}

const FlightController::Output& FlightController::tick(const SensorFrame& s)
{
    constexpr float dt = 1.0f / kHzRate;

    ahrs_.update(s, dt, st_);
    st_.agl = s.agl;

    // "No new sample this tick" and "the sensor is gone" are different things
    // and must not share a branch. A 10 Hz GPS legitimately has no new fix on
    // 99.9% of ticks at 1 kHz; treating that as a loss and zeroing velocity
    // removes the damping the position loop depends on and the vehicle falls.
    if (est_mode_ == 2) {
        kf_.predict(s.accel, st_.q, dt);
        if (s.pos_valid) {
            kf_.fuse(s.pos, s.vel, s.pos_lag_ms, s.pos_sigma_m, s.pos_sigma_v);
            pos_stale_ = 0;
        } else { ++pos_stale_; }
        if (pos_stale_ < kPosStaleTicks && kf_.ready()) {
            st_.pos = kf_.pos();
            st_.vel = kf_.vel();
            if (s.agl > 0.0f && s.agl < 50.0f) st_.pos.z = s.agl;
        } else if (pos_stale_ >= kPosStaleTicks) {
            if (s.agl > 0.0f && s.agl < 50.0f) st_.pos.z = s.agl;
            st_.vel = Vec3{};
        }
#ifdef PX1_WITH_POSEST
    } else if (est_mode_ == 1) {
        est_.predict(s.accel, st_.q, dt);
        if (s.pos_valid) {
            const float gap = (pos_stale_ ? pos_stale_ : 1) * dt;
            est_.fuse(s.pos, s.vel, s.pos_lag_ms, gap, st_.q);
            pos_stale_ = 0;
        } else { ++pos_stale_; }
        if (pos_stale_ < kPosStaleTicks && est_.ready()) {
            st_.pos = est_.pos();
            st_.vel = est_.vel();
            if (s.agl > 0.0f && s.agl < 50.0f) st_.pos.z = s.agl;
        } else if (pos_stale_ >= kPosStaleTicks) {
            if (s.agl > 0.0f && s.agl < 50.0f) st_.pos.z = s.agl;
            st_.vel = Vec3{};
        }
#endif
    } else if (s.pos_valid) {
        st_.pos = s.pos;
        st_.vel = s.vel;
        pos_stale_ = 0;
    } else if (pos_stale_ < kPosStaleTicks) {
        // between fixes: hold the last estimate and coast. Altitude is still
        // directly observable, so keep the vertical loop closed on it.
        ++pos_stale_;
        if (s.agl > 0.0f && s.agl < 50.0f) st_.pos.z = s.agl;
    } else {
        // genuinely lost: horizontal position is unobservable, so stop
        // pretending to know it. Zeroing velocity here removes the damping
        // term on purpose - the vehicle should hold level and descend, not
        // chase a position it can no longer measure.
        ++pos_stale_;
        if (s.agl > 0.0f && s.agl < 50.0f) st_.pos.z = s.agl;
        st_.vel = Vec3{};
    }

    // A fix carries its own age; the interval between fixes adds half a
    // sample of zero-order hold on top. Both are measured, not assumed.
    if (s.pos_valid) {
        const float zoh = 0.5f * static_cast<float>(fix_gap_) * dt * 1000.0f;
        ctl_.scheduleForDelay(s.pos_lag_ms + zoh);
        fix_gap_ = 0;
    } else if (fix_gap_ < 10000) {
        ++fix_gap_;
    }

    checkFaults(s);

    if (!out_.armed || out_.mode == Mode::Disarmed) {
        for (int i = 0; i < kRotors; ++i) out_.thrust[i] = 0.0f;
        ++tick_;
        return out_;
    }

    if (tick_ % kDivNav == 0) {
        switch (out_.mode) {
        case Mode::Takeoff:
            if (std::fabs(st_.pos.z - out_.sp_pos.z) < 0.12f) out_.mode = Mode::Hover;
            break;
        case Mode::Mission: {
            const Vec3 d = out_.sp_pos - st_.pos;
            if (d.norm() < 0.20f) out_.mode = Mode::Hover;
            break; }
        case Mode::Failsafe:
            // Controlled descent in place, not a motor cut. A cut from 1.2 m
            // destroys the airframe; a descent does not.
            // descend in place; with no fix, x/y error is already zero so the
            // vehicle simply holds level while the rangefinder closes altitude
            out_.sp_pos = {st_.pos.x, st_.pos.y, 0.0f};
            if (st_.agl < 0.06f) { out_.armed = false; out_.mode = Mode::Disarmed; }
            break;
        case Mode::Land:
            out_.sp_pos.z = 0.0f;
            if (st_.agl < 0.06f) { out_.armed = false; out_.mode = Mode::Disarmed; }
            break;
        default: break;
        }
    }

    if (tick_ % kDivPos == 0) ctl_.position(st_, out_.sp_pos, 1.0f / kHzPos);
    if (tick_ % kDivAtt == 0) ctl_.attitude(st_, out_.sp_yaw,  1.0f / kHzAtt);

    const Mixer::Result r = ctl_.rate(st_, dt);
    for (int i = 0; i < kRotors; ++i) out_.thrust[i] = r.thrust[i];
    if (r.saturated) { if (out_.sat_count < 0xFFFF) ++out_.sat_count; }
    else             { out_.sat_count = 0; }

    ++tick_;
    return out_;
}

} // namespace px1
