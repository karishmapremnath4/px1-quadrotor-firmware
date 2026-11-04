#include "kf.hpp"

namespace px1 {

void Axis1D::predict(float accel, float dt, float sigma_a)
{
    p += v * dt;
    v += accel * dt;

    // P = F P F' + Q,  F = [[1, dt], [0, 1]]
    const float P00n = P00 + 2.0f*dt*P01 + dt*dt*P11;
    const float P01n = P01 + dt*P11;

    // Q from a continuous white-noise acceleration of sigma_a
    const float s2 = sigma_a * sigma_a;
    const float dt2 = dt*dt, dt3 = dt2*dt, dt4 = dt2*dt2;
    P00 = P00n + 0.25f*s2*dt4;
    P01 = P01n + 0.50f*s2*dt3;
    P11 = P11  +       s2*dt2;
}

float Axis1D::update(float z, float R, bool measure_velocity)
{
    // H is [1 0] for a position measurement, [0 1] for velocity
    const float Phh = measure_velocity ? P11 : P00;
    const float Pph = measure_velocity ? P01 : P00;   // cov(p, measured)
    const float Pvh = measure_velocity ? P11 : P01;   // cov(v, measured)
    const float y   = z - (measure_velocity ? v : p);

    const float S = Phh + R;
    if (S < 1e-12f) return 0.0f;
    const float inv = 1.0f / S;
    const float nis = y * y * inv;                    // normalised innovation^2

    const float Kp = Pph * inv;
    const float Kv = Pvh * inv;

    p += Kp * y;
    v += Kv * y;

    // Joseph-free covariance update: P = (I - K H) P
    const float P00n = P00 - Kp * Pph;
    const float P01n = P01 - Kp * Pvh;
    const float P11n = P11 - Kv * Pvh;
    P00 = P00n; P01 = P01n; P11 = P11n;

    // keep it symmetric-positive: a covariance that goes negative diverges
    if (P00 < 1e-9f) P00 = 1e-9f;
    if (P11 < 1e-9f) P11 = 1e-9f;
    return nis;
}

void Kf3::reset()
{
    ax_ = Axis1D{}; ay_ = Axis1D{}; az_ = Axis1D{};
    head_ = 0; filled_ = 0; nis_ = 0.0f; rejected_ = 0;
}

void Kf3::predict(const Vec3& a_body, const Quat& q, float dt)
{
    const float w=q.w, x=q.x, y=q.y, z=q.z;
    const Vec3 aw{
        (1-2*(y*y+z*z))*a_body.x + 2*(x*y - w*z)*a_body.y + 2*(x*z + w*y)*a_body.z,
        2*(x*y + w*z)*a_body.x + (1-2*(x*x+z*z))*a_body.y + 2*(y*z - w*x)*a_body.z,
        2*(x*z - w*y)*a_body.x + 2*(y*z + w*x)*a_body.y + (1-2*(x*x+y*y))*a_body.z - kG
    };
    ax_.predict(aw.x, dt, kSigmaA);
    ay_.predict(aw.y, dt, kSigmaA);
    az_.predict(aw.z, dt, kSigmaA);

    hist_[head_] = Sample{pos(), vel()};
    head_ = (head_ + 1) % kHist;
    if (filled_ < kHist) ++filled_;
}

void Kf3::fuse(const Vec3& pm, const Vec3& vm,
               float lag_ms, float sigma_m, float sigma_v)
{
    if (filled_ < 2) {
        ax_.p = pm.x; ay_.p = pm.y; az_.p = pm.z;
        ax_.v = vm.x; ay_.v = vm.y; az_.v = vm.z;
        return;
    }

    // The fix describes the state at t - lag. Rather than correcting the past
    // and re-propagating (which needs the whole covariance history), the
    // measurement is brought forward: the innovation is computed against the
    // historical state, and the measurement noise is inflated by how far the
    // vehicle could have moved since, which is exactly the extra uncertainty
    // that delay introduces.
    int back = static_cast<int>(lag_ms + 0.5f);
    if (back < 0)           back = 0;
    if (back > filled_ - 1) back = filled_ - 1;
    int idx = head_ - 1 - back;
    while (idx < 0) idx += kHist;
    const Sample& then = hist_[idx];

    const float lag_s = static_cast<float>(back) * 0.001f;
    const float grow  = 0.5f * kSigmaA * lag_s * lag_s;   // m of extra doubt
    const float Rp    = sigma_m*sigma_m + grow*grow;
    const float Rv    = sigma_v*sigma_v + (kSigmaA*lag_s)*(kSigmaA*lag_s);

    // innovation against the past, applied to the present
    const Vec3 zp = pos() + (pm - then.p);
    const Vec3 zv = vel() + (vm - then.v);

    float nis = 0.0f;
    nis += ax_.update(zp.x, Rp, false);
    nis += ay_.update(zp.y, Rp, false);
    nis += az_.update(zp.z, Rp, false);
    nis_ = nis;

    // gate on the position innovation before trusting the velocity one
    if (nis > kNisGate) { ++rejected_; return; }

    ax_.update(zv.x, Rv, true);
    ay_.update(zv.y, Rv, true);
    az_.update(zv.z, Rv, true);
}

} // namespace px1
