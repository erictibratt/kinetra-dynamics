#pragma once

#include "kinetra/mechanics.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace kinetra::desktop {

struct Vec {
    float x{}, y{}, z{};
    Vec operator+(Vec b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec operator*(float s) const { return {x * s, y * s, z * s}; }
};

inline float dot(Vec a, Vec b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec cross(Vec a, Vec b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
inline float length(Vec a) { return std::sqrt(dot(a, a)); }
inline Vec unit(Vec a) { return a * (1 / std::max(1e-9f, length(a))); }

struct Mat {
    std::array<float, 16> v{};
    Mat operator*(const Mat& b) const {
        Mat result;
        for (int col = 0; col < 4; ++col)
            for (int row = 0; row < 4; ++row)
                for (int i = 0; i < 4; ++i)
                    result.v[col*4 + row] += v[i*4 + row] * b.v[col*4 + i];
        return result;
    }
};

inline Mat transform(Vec position, Vec x, Vec y, Vec z) {
    return {{x.x,x.y,x.z,0, y.x,y.y,y.z,0, z.x,z.y,z.z,0, position.x,position.y,position.z,1}};
}

inline Mat scaleBox(Vec position, Vec extent, float angle = 0) {
    const float s = std::sin(angle), c = std::cos(angle);
    return transform(position, {c*extent.x,-s*extent.x,0}, {s*extent.y,c*extent.y,0}, {0,0,extent.z});
}

inline Mat cylinder(Vec a, Vec b, float radius) {
    const Vec y = unit(b - a);
    const Vec x = unit(cross(y, std::abs(y.z) > 0.9f ? Vec{1,0,0} : Vec{0,0,1}));
    return transform((a + b)*0.5f, x*radius, b-a, cross(x,y)*radius);
}

inline Mat perspective(float radians, float aspect, float nearPlane, float farPlane) {
    const float f = 1 / std::tan(radians * 0.5f);
    return {{f/aspect,0,0,0, 0,f,0,0, 0,0,(farPlane+nearPlane)/(nearPlane-farPlane),-1,
             0,0,2*farPlane*nearPlane/(nearPlane-farPlane),0}};
}

inline Mat ortho(float span, float nearPlane, float farPlane) {
    return {{1/span,0,0,0, 0,1/span,0,0, 0,0,-2/(farPlane-nearPlane),0,
             0,0,-(farPlane+nearPlane)/(farPlane-nearPlane),1}};
}

inline Mat lookAt(Vec eye, Vec target) {
    const auto z = unit(eye-target), x = unit(cross({0,1,0},z)), y = cross(z,x);
    return {{x.x,y.x,z.x,0, x.y,y.y,z.y,0, x.z,y.z,z.z,0,
             -dot(x,eye),-dot(y,eye),-dot(z,eye),1}};
}

} // namespace kinetra::desktop
