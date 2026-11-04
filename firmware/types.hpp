// Shared value types and airframe constants.
// Separated so the estimator and the controller can both use them without a
// circular include.
#pragma once
#include <cstdint>
#include <cmath>

namespace px1 {

// ---------- airframe (must match sim/quadrotor.xml) ----------
inline constexpr int   kRotors   = 4;
inline constexpr float kArmL     = 0.080f;   // rotor x/y offset from CoG, m
inline constexpr float kTorqueK  = 0.0107f;  // rotor drag torque / thrust, m
inline constexpr float kThrustMax= 8.0f;     // per rotor, N
inline constexpr float kMass     = 0.794f;
inline constexpr float kG        = 9.81f;

inline constexpr int kHzRate = 1000, kHzAtt = 250, kHzPos = 50, kHzNav = 10;

// ---------- small maths types ----------
struct Vec3 {
    float x{}, y{}, z{};
    constexpr Vec3 operator+(const Vec3& o) const { return {x+o.x, y+o.y, z+o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x-o.x, y-o.y, z-o.z}; }
    constexpr Vec3 operator*(float s)       const { return {x*s, y*s, z*s}; }
    constexpr Vec3 cross(const Vec3& o) const {
        return {y*o.z - z*o.y, z*o.x - x*o.z, x*o.y - y*o.x};
    }
    float norm() const { return std::sqrt(x*x + y*y + z*z); }
    bool  operator==(const Vec3& o) const { return x==o.x && y==o.y && z==o.z; }
};

struct Quat {
    float w{1}, x{}, y{}, z{};
    void normalise() {
        float n = std::sqrt(w*w + x*x + y*y + z*z);
        if (n < 1e-9f) { w = 1; x = y = z = 0; return; }
        const float r = 1.0f / n;
        w *= r; x *= r; y *= r; z *= r;
    }
    Vec3 toEuler() const;                 // roll, pitch, yaw (rad)
};

} // namespace px1
