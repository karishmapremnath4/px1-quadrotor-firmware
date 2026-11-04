#include "px1.hpp"
namespace px1 {

// Saturation policy: a quadrotor that clips a motor loses the moment it asked
// for, and losing a moment is what makes it flip. So when the exact solution
// leaves [0, kThrustMax] we surrender collective thrust first and keep the
// moments. Only if the moments alone still will not fit do we scale them.
Mixer::Result Mixer::solve(float collective, float tx, float ty, float tz)
{
    constexpr float iL = 1.0f / (4.0f * kArmL);
    constexpr float iK = 1.0f / (4.0f * kTorqueK);

    float mom[kRotors];
    for (int i = 0; i < kRotors; ++i)
        mom[i] = kRoll[i]*tx*iL + kPitch[i]*ty*iL + kYaw[i]*tz*iK;

    float lo = mom[0], hi = mom[0];
    for (int i = 1; i < kRotors; ++i) {
        if (mom[i] < lo) lo = mom[i];
        if (mom[i] > hi) hi = mom[i];
    }

    Result r{};
    r.saturated = false;

    if (const float span = hi - lo; span > kThrustMax) {
        const float k = kThrustMax / span;          // moments alone do not fit
        for (int i = 0; i < kRotors; ++i) mom[i] *= k;
        lo *= k; hi *= k;
        r.saturated = true;
    }

    float c = collective * 0.25f;
    if (c + lo < 0.0f)          { c = -lo;              r.saturated = true; }
    if (c + hi > kThrustMax)    { c = kThrustMax - hi;  r.saturated = true; }

    for (int i = 0; i < kRotors; ++i) {
        float t = c + mom[i];
        if (t < 0.0f)        t = 0.0f;
        if (t > kThrustMax)  t = kThrustMax;
        r.thrust[i] = t;
    }
    return r;
}

} // namespace px1
