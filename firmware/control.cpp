#include "px1.hpp"
namespace px1 {

float Pid::step(float err, float dt)
{
    i_ += err * dt;
    if (i_ >  ilim_) i_ =  ilim_;     // anti-windup: a quad that winds up on
    if (i_ < -ilim_) i_ = -ilim_;     // the ground flips on takeoff
    float d = 0.0f;
    if (has_prev_) d = (err - prev_) / dt;
    prev_ = err; has_prev_ = true;
    float u = kp_*err + ki_*i_ + kd_*d;
    if (u >  olim_) u =  olim_;
    if (u < -olim_) u = -olim_;
    return u;
}

// Gains. Rate loop is N.m per rad/s; attitude is rad/s per rad; position is
// m/s^2 per m. Each loop is at least 4x slower than the one it commands,
// which is the condition for the cascade to stay stable.
Controller::Controller()
  : rate_r_(0.028f, 0.040f, 0.00035f, 0.30f, 0.45f),
    rate_p_(0.032f, 0.045f, 0.00040f, 0.30f, 0.45f),
    rate_y_(0.040f, 0.030f, 0.0f,     0.30f, 0.20f),
    att_r_ (7.0f, 0.0f, 0.0f, 0.0f, 4.0f),
    att_p_ (7.0f, 0.0f, 0.0f, 0.0f, 4.0f),
    att_y_ (3.0f, 0.0f, 0.0f, 0.0f, 2.0f),
    // No derivative term on the position loops. Differencing position at
    // 50 Hz multiplies the change by 50, so millimetre jitter becomes tens of
    // milli-g of demand - and it is redundant, because velocity is measured
    // directly and subtracted below. Never difference a signal you already have.
    // Output limit is an ACCELERATION limit, and it is what caps disturbance
    // rejection - not the 23 deg tilt limit. At 0.45 m/s^2 the loop could only
    // command 2.6 deg of tilt and lost position in a 1.0 N wind (13% of weight).
    // The tilt limit allows 4.2 m/s^2, so 0.45 wasted ~7x of the available
    // authority. Raised to 4.0 m/s^2; the tilt clamp is now the binding limit.
    //
    // The integral LIMIT was the next thing in the way, and randomised trials
    // with wind are what found it. ki * ilim is the most acceleration the
    // integrator can ever contribute: at ki 0.12 and ilim 1.0 that was
    // 0.12 m/s^2, while 1 N of wind on this 0.79 kg airframe needs 1.27. The
    // integrator saturated within a second and the proportional term held the
    // rest as a standing offset, 87 cm per newton, rising linearly with wind
    // because that is what a P term does against a constant force.
    //
    // ki 0.30 with ilim 8.0 gives 2.4 m/s^2 of integral authority, enough for
    // 1.9 N. Steady offset at 1 N falls from 86.8 cm to 2.1 cm. The clamp is
    // kept rather than removed: an integrator with no bound still flips a quad
    // that winds up on the ground.
    pos_x_ (1.3f, 0.30f, 0.0f, 8.0f, 4.0f),
    pos_y_ (1.3f, 0.30f, 0.0f, 8.0f, 4.0f),
    pos_z_ (5.0f, 2.00f, 0.0f, 3.0f, 9.00f)
{}

void Controller::scheduleForDelay(float d_ms)
{
    // Thresholds sit one step inside each measured limit, so a sensor is never
    // run at the gain that was only marginally stable for its delay.
    float kp, kv;
    if      (d_ms <  60.0f) { kp = 1.3f; kv = 2.4f; }
    else if (d_ms < 120.0f) { kp = 0.9f; kv = 2.4f; }
    else if (d_ms < 190.0f) { kp = 0.6f; kv = 3.2f; }
    else                    { kp = 0.4f; kv = 3.2f; }
    if (kp == pos_x_.kp()) return;        // nothing to do, keep the integrator
    pos_x_.setGains(kp, 0.0f);
    pos_y_.setGains(kp, 0.0f);
    kv_xy_ = kv;
}

void Controller::reset()
{
    rate_r_.reset(); rate_p_.reset(); rate_y_.reset();
    att_r_.reset();  att_p_.reset();  att_y_.reset();
    pos_x_.reset();  pos_y_.reset();  pos_z_.reset();
    rate_sp_ = {}; tilt_r_ = tilt_p_ = 0.0f; thrust_sp_ = kMass * kG;
}

void Controller::position(const State& st, Vec3 sp, float dt)
{
    if (tilt_override_) {                 // inner-loop sweep: hold altitude only
        float ct = std::cos(st.rpy.x) * std::cos(st.rpy.y);
        if (ct < 0.5f) ct = 0.5f;
        const float az = pos_z_.step(sp.z - st.pos.z, dt) - 3.2f*st.vel.z;
        thrust_sp_ = kMass * (kG + az) / ct;
        if (thrust_sp_ < 0.0f)               thrust_sp_ = 0.0f;
        if (thrust_sp_ > kRotors*kThrustMax) thrust_sp_ = kRotors*kThrustMax;
        return;
    }
    // world-frame acceleration demand, with velocity damping
    // Velocity damping set by MEASUREMENT, not by the second-order formula.
    // kv = 1.6 is what zeta = kv/(2*sqrt(kp)) = 0.70 predicts, but a swept
    // frequency response showed a +4.5 dB resonant peak at 0.25 Hz - a real
    // damping ratio of 0.30, because the attitude and rate loops below this
    // one contribute phase lag the single-loop formula does not know about.
    // kv = 2.4 flattens the peak to -0.1 dB and improves position tracking
    // from 30 mm to 23 mm. See docs/RESULTS.md Part 6 and sim/bode.py.
    const float ax = pos_x_.step(sp.x - st.pos.x, dt) - kv_xy_*st.vel.x;
    const float ay = pos_y_.step(sp.y - st.pos.y, dt) - kv_xy_*st.vel.y;
    const float az = pos_z_.step(sp.z - st.pos.z, dt) - 3.2f*st.vel.z;

    // Underactuation made explicit: the only way to get horizontal force is
    // to point the thrust vector sideways, so a position error becomes a
    // tilt command. Rotate into the yawed body frame first.
    const float cy = std::cos(st.rpy.z), sy = std::sin(st.rpy.z);
    const float bx =  ax*cy + ay*sy;
    const float by = -ax*sy + ay*cy;

    tilt_p_ =  bx / kG;
    tilt_r_ = -by / kG;
    if (tilt_p_ >  kTiltMax) tilt_p_ =  kTiltMax;
    if (tilt_p_ < -kTiltMax) tilt_p_ = -kTiltMax;
    if (tilt_r_ >  kTiltMax) tilt_r_ =  kTiltMax;
    if (tilt_r_ < -kTiltMax) tilt_r_ = -kTiltMax;

    // Collective must grow as 1/cos(tilt) or the craft sinks while banking.
    float ct = std::cos(st.rpy.x) * std::cos(st.rpy.y);
    if (ct < 0.5f) ct = 0.5f;
    thrust_sp_ = kMass * (kG + az) / ct;
    if (thrust_sp_ < 0.0f)                 thrust_sp_ = 0.0f;
    if (thrust_sp_ > kRotors*kThrustMax)   thrust_sp_ = kRotors*kThrustMax;
}

void Controller::attitude(const State& st, float yaw_sp, float dt)
{
    float ey = yaw_sp - st.rpy.z;
    while (ey >  3.14159265f) ey -= 6.28318531f;   // shortest way round
    while (ey < -3.14159265f) ey += 6.28318531f;
    rate_sp_.x = att_r_.step(tilt_r_ - st.rpy.x, dt);
    rate_sp_.y = att_p_.step(tilt_p_ - st.rpy.y, dt);
    rate_sp_.z = att_y_.step(ey, dt);
}

Mixer::Result Controller::rate(const State& st, float dt)
{
    const float tx = rate_r_.step(rate_sp_.x - st.rate.x, dt);
    const float ty = rate_p_.step(rate_sp_.y - st.rate.y, dt);
    const float tz = rate_y_.step(rate_sp_.z - st.rate.z, dt);
    return Mixer::solve(thrust_sp_, tx, ty, tz);
}

} // namespace px1
