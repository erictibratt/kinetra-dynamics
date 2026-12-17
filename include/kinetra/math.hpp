#pragma once

#include <cmath>

namespace kinetra {

// Small fixed-size 3D math types for the vehicle and track cores. Body frame
// follows ISO 8855: x forward, y left, z up; rotations are right-handed.
struct Vec3 {
    double x{}, y{}, z{};

    constexpr Vec3 operator+(const Vec3& other) const { return {x + other.x, y + other.y, z + other.z}; }
    constexpr Vec3 operator-(const Vec3& other) const { return {x - other.x, y - other.y, z - other.z}; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    constexpr Vec3 operator*(double scale) const { return {x * scale, y * scale, z * scale}; }
    constexpr Vec3 operator/(double scale) const { return {x / scale, y / scale, z / scale}; }
    Vec3& operator+=(const Vec3& other) { x += other.x; y += other.y; z += other.z; return *this; }
    Vec3& operator-=(const Vec3& other) { x -= other.x; y -= other.y; z -= other.z; return *this; }
};

inline constexpr Vec3 operator*(double scale, const Vec3& v) { return v * scale; }
inline constexpr double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double normSquared(const Vec3& v) { return dot(v, v); }
inline double length(const Vec3& v) { return std::sqrt(normSquared(v)); }
inline Vec3 normalized(const Vec3& v) {
    const double magnitude = length(v);
    return magnitude > 1e-15 ? v / magnitude : Vec3{};
}

struct Quat {
    double w{1.0}, x{}, y{}, z{};

    static Quat identity() { return {}; }
    static Quat fromAxisAngle(const Vec3& axis, double angle) {
        const Vec3 unit = kinetra::normalized(axis);
        const double half = 0.5 * angle;
        const double sine = std::sin(half);
        return {std::cos(half), unit.x * sine, unit.y * sine, unit.z * sine};
    }
    static Quat fromYaw(double yaw) { return fromAxisAngle({0, 0, 1}, yaw); }
    static Quat fromEuler(double roll, double pitch, double yaw) {
        // Intrinsic body sequence: yaw, pitch (about body y), roll (about body x).
        return fromYaw(yaw) * fromAxisAngle({0, 1, 0}, pitch) * fromAxisAngle({1, 0, 0}, roll);
    }
    Quat conjugate() const { return {w, -x, -y, -z}; }
    Quat operator*(const Quat& other) const {
        return {
            w * other.w - x * other.x - y * other.y - z * other.z,
            w * other.x + x * other.w + y * other.z - z * other.y,
            w * other.y - x * other.z + y * other.w + z * other.x,
            w * other.z + x * other.y - y * other.x + z * other.w,
        };
    }
    Quat operator*(double scale) const { return {w * scale, x * scale, y * scale, z * scale}; }
    Quat operator+(const Quat& other) const { return {w + other.w, x + other.x, y + other.y, z + other.z}; }
    double normSquared() const { return w * w + x * x + y * y + z * z; }
    Quat normalized() const {
        const double magnitude = std::sqrt(normSquared());
        if (!(magnitude > 1e-15)) return identity();
        return {w / magnitude, x / magnitude, y / magnitude, z / magnitude};
    }
    Vec3 rotate(const Vec3& v) const {
        const Vec3 u{x, y, z};
        const Vec3 t = 2.0 * cross(u, v);
        return v + w * t + cross(u, t);
    }
    Vec3 inverseRotate(const Vec3& v) const { return conjugate().rotate(v); }
};

// Rigid-body inertia tensor in the body frame (principal axes).
struct BodyInertia {
    double roll{520.0};   // kg m^2 about body x
    double pitch{1750.0}; // kg m^2 about body y
    double yaw{2300.0};   // kg m^2 about body z
};

} // namespace kinetra
