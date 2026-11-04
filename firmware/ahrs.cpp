#include "px1.hpp"
namespace px1 {

Vec3 Quat::toEuler() const
{
    Vec3 e;
    e.x = std::atan2(2.0f*(w*x + y*z), 1.0f - 2.0f*(x*x + y*y));
    const float sp = 2.0f*(w*y - z*x);
    e.y = (sp >  1.0f) ?  1.57079633f
        : (sp < -1.0f) ? -1.57079633f : std::asin(sp);
    e.z = std::atan2(2.0f*(w*z + x*y), 1.0f - 2.0f*(y*y + z*z));
    return e;
}

static inline float clamp(float v, float lim)
{
    return v > lim ? lim : (v < -lim ? -lim : v);
}

void Ahrs::update(const SensorFrame& s, float dt, State& st)
{
    const Quat q = st.q;

    // gravity direction predicted by the current attitude, in body frame
    const Vec3 v{ 2.0f*(q.x*q.z - q.w*q.y),
                  2.0f*(q.w*q.x + q.y*q.z),
                  q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z };

    // Measured gravity, trusted only when |a| is near 1 g. Under acceleration
    // an accelerometer does not point at gravity, so gating on magnitude is
    // what stops a climbing manoeuvre from tilting the estimate.
    // Gate on the HORIZONTAL body component, not on magnitude.
    //
    // A quadrotor's thrust acts purely along body z, so in the absence of
    // acceleration and drag the specific force has no horizontal body
    // component at all. Any that appears is translation, not tilt - and using
    // it as a gravity reference is what makes the filter under-report attitude
    // by up to 2x during slow manoeuvres (Part 7 of docs/RESULTS.md).
    //
    // The old magnitude gate could not see this: in steady tilted flight |f|
    // stays near g while its direction is wrong. Magnitude is the wrong
    // observable; the horizontal body component is the right one.
    Vec3 e{};
    const float an = s.accel.norm();
    const float horiz = std::sqrt(s.accel.x*s.accel.x + s.accel.y*s.accel.y);
    if (an > 6.0f && an < 13.5f && horiz < kHorizGate) {
        const Vec3 a = s.accel * (1.0f / an);
        e = a.cross(v);                       // rotation error, small-angle
    }

    // magnetometer corrects heading only
    const float mn = s.mag.norm();
    if (mn > 1e-6f) {
        const Vec3 m = s.mag * (1.0f / mn);
        const float hx = 2.0f*(m.x*(0.5f - q.y*q.y - q.z*q.z)
                             + m.y*(q.x*q.y - q.w*q.z)
                             + m.z*(q.x*q.z + q.w*q.y));
        const float hy = 2.0f*(m.x*(q.x*q.y + q.w*q.z)
                             + m.y*(0.5f - q.x*q.x - q.z*q.z)
                             + m.z*(q.y*q.z - q.w*q.x));
        const float bx = std::sqrt(hx*hx + hy*hy);
        const float wx = 2.0f*bx*(0.5f - q.y*q.y - q.z*q.z);
        const float wy = 2.0f*bx*(q.x*q.y - q.w*q.z);
        e.z += kKpMag * (m.x*wy - m.y*wx);
    }

    // Bias integrator. This is the half that beats a plain complementary
    // filter, and the half that must be clamped or a long hover walks it away.
    st.gyro_bias = st.gyro_bias + e * (kKiAcc * dt);
    st.gyro_bias = { clamp(st.gyro_bias.x, kBiasMax),
                     clamp(st.gyro_bias.y, kBiasMax),
                     clamp(st.gyro_bias.z, kBiasMax) };

    const Vec3 g = s.gyro - st.gyro_bias + e * kKpAcc;

    // first-order quaternion integration
    const float h = 0.5f * dt;
    Quat n;
    n.w = q.w + h*(-q.x*g.x - q.y*g.y - q.z*g.z);
    n.x = q.x + h*( q.w*g.x + q.y*g.z - q.z*g.y);
    n.y = q.y + h*( q.w*g.y - q.x*g.z + q.z*g.x);
    n.z = q.z + h*( q.w*g.z + q.x*g.y - q.y*g.x);
    n.normalise();

    st.q    = n;
    st.rpy  = n.toEuler();
    st.rate = s.gyro - st.gyro_bias;
}

} // namespace px1
