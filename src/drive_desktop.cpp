#include "kinetra/config.hpp"
#include "kinetra/drive_session.hpp"
#include "win_audio.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <windowsx.h>
#include <GL/gl.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace kinetra;
using namespace kinetra::desktop;
using Clock = std::chrono::steady_clock;

#ifndef GL_ARRAY_BUFFER
#define GL_ARRAY_BUFFER 0x8892
#endif
#ifndef GL_STATIC_DRAW
#define GL_STATIC_DRAW 0x88E4
#endif
#ifndef GL_DYNAMIC_DRAW
#define GL_DYNAMIC_DRAW 0x88E8
#endif
#ifndef GL_VERTEX_SHADER
#define GL_VERTEX_SHADER 0x8B31
#endif
#ifndef GL_FRAGMENT_SHADER
#define GL_FRAGMENT_SHADER 0x8B30
#endif
#ifndef GL_COMPILE_STATUS
#define GL_COMPILE_STATUS 0x8B81
#endif
#ifndef GL_LINK_STATUS
#define GL_LINK_STATUS 0x8B82
#endif
#ifndef GL_BGR
#define GL_BGR 0x80E0
#endif
#ifndef GL_MULTISAMPLE
#define GL_MULTISAMPLE 0x809D
#endif

// ---------------------------------------------------------------------------
// Small float render math (column-major matrices, world z up)
// ---------------------------------------------------------------------------
struct V3 {
    float x{}, y{}, z{};
    V3 operator+(V3 b) const { return {x + b.x, y + b.y, z + b.z}; }
    V3 operator-(V3 b) const { return {x - b.x, y - b.y, z - b.z}; }
    V3 operator-() const { return {-x, -y, -z}; }
    V3 operator*(float s) const { return {x * s, y * s, z * s}; }
};
inline V3 operator*(float s, V3 v) { return v * s; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float length(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 unit(V3 a) { const float l = length(a); return l > 1e-12f ? a * (1.0f / l) : V3{0, 0, 0}; }
inline V3 toV3(const Vec3& v) { return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)}; }

struct M4 {
    float m[16]{};
    static M4 identity() {
        M4 r;
        r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
        return r;
    }
    static M4 translation(V3 p) {
        M4 r = identity();
        r.m[12] = p.x; r.m[13] = p.y; r.m[14] = p.z;
        return r;
    }
    static M4 scale(V3 s) {
        M4 r = identity();
        r.m[0] = s.x; r.m[5] = s.y; r.m[10] = s.z;
        return r;
    }
    static M4 rotX(float a) {
        M4 r = identity();
        const float c = std::cos(a), s = std::sin(a);
        r.m[5] = c; r.m[6] = s; r.m[9] = -s; r.m[10] = c;
        return r;
    }
    static M4 rotY(float a) {
        M4 r = identity();
        const float c = std::cos(a), s = std::sin(a);
        r.m[0] = c; r.m[2] = -s; r.m[8] = s; r.m[10] = c;
        return r;
    }
    static M4 rotZ(float a) {
        M4 r = identity();
        const float c = std::cos(a), s = std::sin(a);
        r.m[0] = c; r.m[1] = s; r.m[4] = -s; r.m[5] = c;
        return r;
    }
    static M4 pose(V3 position, const Quat& q) {
        M4 r = identity();
        const Vec3 cx = q.rotate({1, 0, 0});
        const Vec3 cy = q.rotate({0, 1, 0});
        const Vec3 cz = q.rotate({0, 0, 1});
        r.m[0] = static_cast<float>(cx.x); r.m[1] = static_cast<float>(cx.y); r.m[2] = static_cast<float>(cx.z);
        r.m[4] = static_cast<float>(cy.x); r.m[5] = static_cast<float>(cy.y); r.m[6] = static_cast<float>(cy.z);
        r.m[8] = static_cast<float>(cz.x); r.m[9] = static_cast<float>(cz.y); r.m[10] = static_cast<float>(cz.z);
        r.m[12] = position.x; r.m[13] = position.y; r.m[14] = position.z;
        return r;
    }
    static M4 perspective(float fovy, float aspect, float nearPlane, float farPlane) {
        M4 r;
        const float f = 1.0f / std::tan(fovy * 0.5f);
        r.m[0] = f / aspect;
        r.m[5] = f;
        r.m[10] = (farPlane + nearPlane) / (nearPlane - farPlane);
        r.m[11] = -1.0f;
        r.m[14] = (2.0f * farPlane * nearPlane) / (nearPlane - farPlane);
        return r;
    }
    static M4 ortho(float left, float right, float bottom, float top) {
        M4 r = identity();
        r.m[0] = 2.0f / (right - left);
        r.m[5] = 2.0f / (top - bottom);
        r.m[10] = -1.0f;
        r.m[12] = -(right + left) / (right - left);
        r.m[13] = -(top + bottom) / (top - bottom);
        return r;
    }
    static M4 lookAt(V3 eye, V3 target, V3 up) {
        const V3 f = unit(target - eye);
        const V3 s = unit(cross(f, up));
        const V3 u = cross(s, f);
        M4 r = identity();
        r.m[0] = s.x; r.m[4] = s.y; r.m[8] = s.z; r.m[12] = -dot(s, eye);
        r.m[1] = u.x; r.m[5] = u.y; r.m[9] = u.z; r.m[13] = -dot(u, eye);
        r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z; r.m[14] = dot(f, eye);
        r.m[3] = 0; r.m[7] = 0; r.m[11] = 0; r.m[15] = 1;
        return r;
    }
};
inline M4 operator*(const M4& a, const M4& b) {
    M4 r;
    for (int col = 0; col < 4; ++col)
        for (int row = 0; row < 4; ++row)
            for (int k = 0; k < 4; ++k)
                r.m[col * 4 + row] += a.m[k * 4 + row] * b.m[col * 4 + k];
    return r;
}
inline V3 transformPoint(const M4& m, V3 p) {
    return {m.m[0] * p.x + m.m[4] * p.y + m.m[8] * p.z + m.m[12],
            m.m[1] * p.x + m.m[5] * p.y + m.m[9] * p.z + m.m[13],
            m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z + m.m[14]};
}
inline V3 transformVector(const M4& m, V3 p) {
    return {m.m[0] * p.x + m.m[4] * p.y + m.m[8] * p.z,
            m.m[1] * p.x + m.m[5] * p.y + m.m[9] * p.z,
            m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z};
}

// ---------------------------------------------------------------------------
// OpenGL 3.3 function loading
// ---------------------------------------------------------------------------
template <typename T> T glProc(const char* name) {
    const PROC function = wglGetProcAddress(name);
    const auto address = reinterpret_cast<std::uintptr_t>(function);
    if (address <= 3 || address == static_cast<std::uintptr_t>(-1))
        throw std::runtime_error(std::string("OpenGL entry point unavailable: ") + name);
    return reinterpret_cast<T>(function);
}
#define KIN_GL(result, name, args) decltype(static_cast<result (APIENTRY*) args>(nullptr)) name = glProc<result (APIENTRY*) args>("gl" #name)
struct GL3 {
    KIN_GL(void, GenVertexArrays, (GLsizei, GLuint*));
    KIN_GL(void, BindVertexArray, (GLuint));
    KIN_GL(void, DeleteVertexArrays, (GLsizei, const GLuint*));
    KIN_GL(void, GenBuffers, (GLsizei, GLuint*));
    KIN_GL(void, BindBuffer, (GLenum, GLuint));
    KIN_GL(void, BufferData, (GLenum, std::ptrdiff_t, const void*, GLenum));
    KIN_GL(void, DeleteBuffers, (GLsizei, const GLuint*));
    KIN_GL(void, EnableVertexAttribArray, (GLuint));
    KIN_GL(void, VertexAttribPointer, (GLuint, GLint, GLenum, GLboolean, GLsizei, const void*));
    KIN_GL(GLuint, CreateShader, (GLenum));
    KIN_GL(void, ShaderSource, (GLuint, GLsizei, const char* const*, const GLint*));
    KIN_GL(void, CompileShader, (GLuint));
    KIN_GL(void, GetShaderiv, (GLuint, GLenum, GLint*));
    KIN_GL(void, GetShaderInfoLog, (GLuint, GLsizei, GLsizei*, char*));
    KIN_GL(void, DeleteShader, (GLuint));
    KIN_GL(GLuint, CreateProgram, ());
    KIN_GL(void, AttachShader, (GLuint, GLuint));
    KIN_GL(void, LinkProgram, (GLuint));
    KIN_GL(void, GetProgramiv, (GLuint, GLenum, GLint*));
    KIN_GL(void, GetProgramInfoLog, (GLuint, GLsizei, GLsizei*, char*));
    KIN_GL(void, DeleteProgram, (GLuint));
    KIN_GL(void, UseProgram, (GLuint));
    KIN_GL(GLint, GetUniformLocation, (GLuint, const char*));
    KIN_GL(void, UniformMatrix4fv, (GLint, GLsizei, GLboolean, const float*));
    KIN_GL(void, Uniform3f, (GLint, float, float, float));
    KIN_GL(void, Uniform1f, (GLint, float));
    KIN_GL(void, Uniform1i, (GLint, int));
};
#undef KIN_GL

const char* sceneVertexShader = R"GLSL(#version 330 core
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNormal;
layout(location=2) in vec4 aColor;
uniform mat4 uModel;
uniform mat4 uMVP;
out vec3 vWorld;
out vec3 vNormal;
out vec4 vColor;
void main() {
    vec4 world = uModel * vec4(aPos, 1.0);
    vWorld = world.xyz;
    vNormal = mat3(uModel) * aNormal;
    vColor = aColor;
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)GLSL";

const char* sceneFragmentShader = R"GLSL(#version 330 core
in vec3 vWorld;
in vec3 vNormal;
in vec4 vColor;
uniform vec3 uEye;
uniform vec3 uLightDir;
uniform vec3 uFogColor;
uniform float uFogDensity;
uniform float uAlpha;
uniform int uUnlit;
out vec4 frag;
void main() {
    if (uUnlit != 0) {
        frag = vec4(vColor.rgb, vColor.a * uAlpha);
        return;
    }
    vec3 n = normalize(vNormal);
    if (!gl_FrontFacing) n = -n;
    vec3 l = normalize(uLightDir);
    vec3 v = normalize(uEye - vWorld);
    float ndl = max(dot(n, l), 0.0);
    float hemi = 0.45 + 0.25 * (n.z * 0.5 + 0.5);
    vec3 h = normalize(v + l);
    float spec = pow(max(dot(n, h), 0.0), 42.0) * 0.32;
    vec3 col = vColor.rgb * (0.30 + 0.62 * ndl + 0.20 * hemi) + vec3(spec);
    float fog = clamp(1.0 - exp(-length(uEye - vWorld) * uFogDensity), 0.0, 0.82);
    col = mix(col, uFogColor, fog);
    frag = vec4(col, vColor.a * uAlpha);
}
)GLSL";

const char* skyVertexShader = R"GLSL(#version 330 core
out vec2 vUv;
void main() {
    vec2 p = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);
    vUv = p * 0.5 + 0.5;
    gl_Position = vec4(p, 1.0, 1.0);
}
)GLSL";

const char* skyFragmentShader = R"GLSL(#version 330 core
in vec2 vUv;
uniform vec3 uHorizon;
uniform vec3 uZenith;
out vec4 frag;
void main() {
    float t = pow(clamp(vUv.y, 0.0, 1.0), 0.65);
    vec3 col = mix(uHorizon, uZenith, t);
    frag = vec4(col, 1.0);
}
)GLSL";

// ---------------------------------------------------------------------------
// Mesh builder (pos, normal, rgba interleaved)
// ---------------------------------------------------------------------------
struct Vtx {
    float p[3];
    float n[3];
    float c[4];
};

struct Color {
    float r{}, g{}, b{}, a{1.0f};
};

Color rgba(float r, float g, float b, float a = 1.0f) { return {r, g, b, a}; }

struct Builder {
    std::vector<Vtx> vertices;
    M4 model = M4::identity();
    bool identityModel = true;

    void clear() { vertices.clear(); model = M4::identity(); identityModel = true; }
    void setModel(const M4& m) {
        model = m;
        identityModel = std::abs(m.m[12]) + std::abs(m.m[13]) + std::abs(m.m[14]) < 1e-9f
            && std::abs(m.m[0] - 1.0f) < 1e-6f && std::abs(m.m[5] - 1.0f) < 1e-6f && std::abs(m.m[10] - 1.0f) < 1e-6f
            && std::abs(m.m[1]) + std::abs(m.m[2]) + std::abs(m.m[4]) + std::abs(m.m[6])
             + std::abs(m.m[8]) + std::abs(m.m[9]) < 1e-6f;
    }
    void vertex(V3 p, V3 n, Color c) {
        if (identityModel) {
            vertices.push_back({{p.x, p.y, p.z}, {n.x, n.y, n.z}, {c.r, c.g, c.b, c.a}});
            return;
        }
        const V3 tp = transformPoint(model, p);
        const V3 tn = transformVector(model, n);
        vertices.push_back({{tp.x, tp.y, tp.z}, {tn.x, tn.y, tn.z}, {c.r, c.g, c.b, c.a}});
    }
    void tri(V3 a, V3 b, V3 c, Color color) {
        const V3 n = unit(cross(b - a, c - a));
        vertex(a, n, color);
        vertex(b, n, color);
        vertex(c, n, color);
    }
    void quad(V3 a, V3 b, V3 c, V3 d, Color color, bool orientUp = false) {
        V3 n = unit(cross(b - a, d - a));
        if (orientUp && n.z < 0) n = -n;
        if (orientUp) {
            if (dot(n, cross(b - a, c - a)) < 0) n = -n;
        }
        auto push = [&](V3 p) { vertex(p, n, color); };
        // Triangles must match the normal's orientation for gl_FrontFacing in the shader.
        const V3 test = cross(b - a, c - a);
        if (dot(test, n) >= 0) {
            push(a); push(b); push(c);
            push(a); push(c); push(d);
        } else {
            push(a); push(c); push(b);
            push(a); push(d); push(c);
        }
    }
    void box(V3 center, V3 half, Color color, const M4& rot = M4::identity()) {
        const M4 saved = model;
        const bool savedIdentity = identityModel;
        setModel(model * M4::translation(center) * rot);
        V3 p[8] = {
            {-half.x, -half.y, -half.z}, {half.x, -half.y, -half.z},
            {half.x, half.y, -half.z}, {-half.x, half.y, -half.z},
            {-half.x, -half.y, half.z}, {half.x, -half.y, half.z},
            {half.x, half.y, half.z}, {-half.x, half.y, half.z},
        };
        auto face = [&](int a, int b, int c, int d) {
            const V3 pa = p[a], pb = p[b], pc = p[c], pd = p[d];
            const V3 n = unit(cross(pb - pa, pd - pa));
            vertex(pa, n, color);
            if (dot(cross(pb - pa, pc - pa), n) >= 0) {
                vertex(pb, n, color); vertex(pc, n, color);
                vertex(pa, n, color); vertex(pc, n, color); vertex(pd, n, color);
            } else {
                vertex(pc, n, color); vertex(pb, n, color);
                vertex(pc, n, color); vertex(pa, n, color); vertex(pd, n, color);
            }
        };
        face(0, 1, 2, 3);
        face(4, 7, 6, 5);
        face(0, 4, 5, 1);
        face(1, 5, 6, 2);
        face(2, 6, 7, 3);
        face(3, 7, 4, 0);
        model = saved;
        identityModel = savedIdentity;
    }
    void cylinder(V3 a, V3 b, float r0, float r1, int segments, Color color, bool caps = true) {
        const V3 axis = b - a;
        const float len = length(axis);
        if (len < 1e-8f) return;
        const V3 w = axis * (1.0f / len);
        const V3 u = unit(cross(w, std::abs(w.z) > 0.9f ? V3{1, 0, 0} : V3{0, 0, 1}));
        const V3 v = cross(w, u);
        std::vector<V3> ring0(static_cast<std::size_t>(segments) + 1);
        std::vector<V3> ring1(static_cast<std::size_t>(segments) + 1);
        for (int i = 0; i <= segments; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(segments) * 6.28318530718f;
            const V3 radial = u * std::cos(t) + v * std::sin(t);
            ring0[static_cast<std::size_t>(i)] = radial;
            ring1[static_cast<std::size_t>(i)] = radial;
        }
        const float slope = (r0 - r1) / len;
        for (int i = 0; i < segments; ++i) {
            const V3 n0 = unit(ring0[static_cast<std::size_t>(i)] + w * slope);
            const V3 n1 = unit(ring0[static_cast<std::size_t>(i + 1)] + w * slope);
            const V3 a0 = a + ring0[static_cast<std::size_t>(i)] * r0;
            const V3 a1 = a + ring0[static_cast<std::size_t>(i + 1)] * r0;
            const V3 b0 = b + ring1[static_cast<std::size_t>(i)] * r1;
            const V3 b1 = b + ring1[static_cast<std::size_t>(i + 1)] * r1;
            vertex(a0, n0, color); vertex(a1, n1, color); vertex(b1, n1, color);
            vertex(a0, n0, color); vertex(b1, n1, color); vertex(b0, n0, color);
        }
        if (caps) {
            const V3 up = w, down = -w;
            for (int i = 0; i < segments; ++i) {
                const V3 radial0 = ring0[static_cast<std::size_t>(i)];
                const V3 radial1 = ring0[static_cast<std::size_t>(i + 1)];
                if (r0 > 1e-6f) {
                    vertex(a, down, color);
                    vertex(a + radial1 * r0, down, color);
                    vertex(a + radial0 * r0, down, color);
                }
                if (r1 > 1e-6f) {
                    vertex(b, up, color);
                    vertex(b + radial0 * r1, up, color);
                    vertex(b + radial1 * r1, up, color);
                }
            }
        }
    }
    void sphere(V3 center, float radius, Color color, int segments = 12, int rings = 8) {
        for (int r = 0; r < rings; ++r) {
            const float a0 = -1.5707963f + 3.14159265f * static_cast<float>(r) / rings;
            const float a1 = -1.5707963f + 3.14159265f * static_cast<float>(r + 1) / rings;
            for (int s = 0; s < segments; ++s) {
                const float b0 = 6.2831853f * static_cast<float>(s) / segments;
                const float b1 = 6.2831853f * static_cast<float>(s + 1) / segments;
                auto point = [&](float lat, float lon) {
                    return V3{std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
                };
                const V3 n00 = point(a0, b0), n01 = point(a0, b1), n10 = point(a1, b0), n11 = point(a1, b1);
                vertex(center + n00 * radius, n00, color);
                vertex(center + n11 * radius, n11, color);
                vertex(center + n10 * radius, n10, color);
                vertex(center + n00 * radius, n00, color);
                vertex(center + n01 * radius, n01, color);
                vertex(center + n11 * radius, n11, color);
            }
        }
    }
    void helix(V3 a, V3 b, float radius, float turns, Color color, float thickness, int segments = 48) {
        const V3 axis = b - a;
        const float len = length(axis);
        if (len < 1e-6f) return;
        const V3 w = axis * (1.0f / len);
        const V3 u = unit(cross(w, std::abs(w.z) > 0.9f ? V3{1, 0, 0} : V3{0, 0, 1}));
        const V3 v = cross(w, u);
        auto pointAt = [&](int i) {
            const float t = static_cast<float>(i) / segments;
            const float ang = t * turns * 6.2831853f;
            return a + axis * t + (u * std::cos(ang) + v * std::sin(ang)) * radius;
        };
        for (int i = 0; i < segments; ++i)
            cylinder(pointAt(i), pointAt(i + 1), thickness, thickness, 5, color, false);
    }
};

// ---------------------------------------------------------------------------
// 5x7 bitmap font and 2D HUD helpers
// ---------------------------------------------------------------------------
std::array<unsigned char, 7> glyph(char ch) {
    switch (ch) {
    case '0': return {14, 17, 19, 21, 25, 17, 14};
    case '1': return {4, 12, 4, 4, 4, 4, 14};
    case '2': return {14, 17, 1, 2, 4, 8, 31};
    case '3': return {30, 1, 1, 14, 1, 1, 30};
    case '4': return {2, 6, 10, 18, 31, 2, 2};
    case '5': return {31, 16, 30, 1, 1, 17, 14};
    case '6': return {6, 8, 16, 30, 17, 17, 14};
    case '7': return {31, 1, 2, 4, 8, 8, 8};
    case '8': return {14, 17, 17, 14, 17, 17, 14};
    case '9': return {14, 17, 17, 15, 1, 2, 12};
    case 'A': return {14, 17, 17, 31, 17, 17, 17};
    case 'B': return {30, 17, 17, 30, 17, 17, 30};
    case 'C': return {14, 17, 16, 16, 16, 17, 14};
    case 'D': return {30, 17, 17, 17, 17, 17, 30};
    case 'E': return {31, 16, 16, 30, 16, 16, 31};
    case 'F': return {31, 16, 16, 30, 16, 16, 16};
    case 'G': return {14, 17, 16, 23, 17, 17, 15};
    case 'H': return {17, 17, 17, 31, 17, 17, 17};
    case 'I': return {14, 4, 4, 4, 4, 4, 14};
    case 'J': return {7, 2, 2, 2, 2, 18, 12};
    case 'K': return {17, 18, 20, 24, 20, 18, 17};
    case 'L': return {16, 16, 16, 16, 16, 16, 31};
    case 'M': return {17, 27, 21, 21, 17, 17, 17};
    case 'N': return {17, 25, 21, 19, 17, 17, 17};
    case 'O': return {14, 17, 17, 17, 17, 17, 14};
    case 'P': return {30, 17, 17, 30, 16, 16, 16};
    case 'Q': return {14, 17, 17, 17, 21, 18, 13};
    case 'R': return {30, 17, 17, 30, 20, 18, 17};
    case 'S': return {15, 16, 16, 14, 1, 1, 30};
    case 'T': return {31, 4, 4, 4, 4, 4, 4};
    case 'U': return {17, 17, 17, 17, 17, 17, 14};
    case 'V': return {17, 17, 17, 17, 17, 10, 4};
    case 'W': return {17, 17, 17, 21, 21, 21, 10};
    case 'X': return {17, 17, 10, 4, 10, 17, 17};
    case 'Y': return {17, 17, 10, 4, 4, 4, 4};
    case 'Z': return {31, 1, 2, 4, 8, 16, 31};
    case '.': return {0, 0, 0, 0, 0, 6, 6};
    case ':': return {0, 6, 6, 0, 6, 6, 0};
    case '-': return {0, 0, 0, 31, 0, 0, 0};
    case '/': return {1, 2, 2, 4, 8, 8, 16};
    case '%': return {25, 26, 2, 4, 8, 11, 19};
    case '+': return {0, 4, 4, 31, 4, 4, 0};
    case '!': return {4, 4, 4, 4, 4, 0, 4};
    case '(': return {2, 4, 8, 8, 8, 4, 2};
    case ')': return {8, 4, 2, 2, 2, 4, 8};
    default: return {0, 0, 0, 0, 0, 0, 0};
    }
}

void addRect(Builder& b, float x, float y, float w, float h, Color c) {
    b.vertex({x, y, 0}, {0, 0, 1}, c);
    b.vertex({x + w, y, 0}, {0, 0, 1}, c);
    b.vertex({x + w, y + h, 0}, {0, 0, 1}, c);
    b.vertex({x, y, 0}, {0, 0, 1}, c);
    b.vertex({x + w, y + h, 0}, {0, 0, 1}, c);
    b.vertex({x, y + h, 0}, {0, 0, 1}, c);
}

void addText(Builder& b, float x, float y, float scale, const std::string& text, Color c) {
    float cursor = x;
    const bool savedIdentity = b.identityModel;
    const M4 savedModel = b.model;
    if (!savedIdentity) b.setModel(M4::identity());
    for (char ch : text) {
        char upper = ch;
        if (upper >= 'a' && upper <= 'z') upper = static_cast<char>(upper - 'a' + 'A');
        const auto rows = glyph(upper);
        for (int r = 0; r < 7; ++r) {
            const unsigned char bits = rows[static_cast<std::size_t>(r)];
            int col = 0;
            while (col < 5) {
                while (col < 5 && !(bits & (1 << (4 - col)))) ++col;
                if (col >= 5) break;
                const int start = col;
                while (col < 5 && (bits & (1 << (4 - col)))) ++col;
                addRect(b, cursor + start * scale, y + r * scale, (col - start) * scale, scale, c);
            }
        }
        cursor += 6.0f * scale;
    }
    if (!savedIdentity) {
        b.model = savedModel;
        b.identityModel = false;
    }
}
float textWidth(const std::string& text, float scale) { return static_cast<float>(text.size()) * 6.0f * scale; }
std::string fixed(double value, int decimals = 0) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::fixed << std::setprecision(decimals) << value;
    return out.str();
}

// ---------------------------------------------------------------------------
// Worker session, audio and snapshot publication
// ---------------------------------------------------------------------------
struct VisualEngineInfo {
    bool valid{};
    int count{};
    double stroke{}, rod{}, bankAngle{};
    ValveTiming intake{}, exhaust{};
    std::array<double, 16> station{}, bankAngleCyl{}, phase{};
};

struct Options {
    std::filesystem::path config, log, capture, ir;
    double seconds{};
    unsigned threads{};
    bool autopilot{};
    bool cuda{};
    bool cutaway{};
    int camera{}; // 0 chase, 1 cockpit, 2 orbit, 3 engine/cutaway
    ExhaustSource source{ExhaustSource::runner};
};

struct SharedInput {
    std::mutex mutex;
    double throttle{}, brake{}, steer{}, handbrake{};
    bool shiftUp{}, shiftDown{}, reset{};
};

struct SharedOutput {
    std::mutex mutex;
    DriveTelemetry telemetry;
    VehicleState vehicle;
    Track::Projection projection;
    EngineState engine;
    WheelDrivelineOutput driveline;
    VisualEngineInfo visual;
    int gear{1};
    double totalRatio{};
    double throughput{};
    std::string error;
    bool ready{};
};

struct Worker {
    Worker(const Options& options, AudioQueue& audio, std::shared_ptr<SharedInput> input,
           std::shared_ptr<SharedOutput> output)
        : options_(options), audio_(audio), input_(std::move(input)), output_(std::move(output)) {
        thread_ = std::jthread([this](std::stop_token stop) { run(stop); });
    }
    ~Worker() {
        thread_.request_stop();
        if (thread_.joinable()) thread_.join();
    }

private:
    void run(std::stop_token stop) {
        try {
            auto config = loadConfig(options_.config);
            DriveOptions driveOptions;
            driveOptions.threads = options_.threads;
            driveOptions.cuda = options_.cuda;
            DriveSession session(std::move(config), {}, {}, defaultTrackConfig(), driveOptions);
            VisualEngineInfo visual;
            visual.valid = true;
            visual.count = session.engine().state().cylinderCount;
            visual.stroke = session.engine().config().stroke;
            visual.rod = session.engine().config().rod;
            visual.bankAngle = session.engine().config().bankAngle;
            visual.intake = session.engine().config().intake;
            visual.exhaust = session.engine().config().exhaust;
            const auto layout = geometry(session.engine().config());
            for (std::size_t i = 0; i < layout.size() && i < visual.station.size(); ++i) {
                visual.station[i] = layout[i].station;
                visual.bankAngleCyl[i] = layout[i].bankAngle;
                visual.phase[i] = layout[i].phase;
            }
            {
                std::lock_guard lock(output_->mutex);
                output_->visual = visual;
            }
            Acoustics mixer(deviceRate, 1.65, 0, session.engine().config().intakeBranches() == 2);
            mixer.setExhaustSource(options_.source);
            if (!options_.ir.empty()) mixer.loadImpulseResponse(options_.ir);
            const auto begin = Clock::now();
            const double simulatedStart = session.time();
            constexpr double lead = 0.12;
            auto lastPublish = begin;
            while (!stop.stop_requested()) {
                DriverInput input;
                {
                    std::lock_guard lock(input_->mutex);
                    input.throttle = input_->throttle;
                    input.brake = input_->brake;
                    input.steer = input_->steer;
                    input.handbrake = input_->handbrake;
                    input.shiftUp = input_->shiftUp;
                    input.shiftDown = input_->shiftDown;
                    input.reset = input_->reset;
                    input_->shiftUp = input_->shiftDown = input_->reset = false;
                }
                if (options_.autopilot) input = autopilotInput(session);
                const auto now = Clock::now();
                const double elapsed = std::chrono::duration<double>(now - begin).count();
                const double targetTime = simulatedStart + elapsed + lead;
                if (session.time() < targetTime - 1e-9) {
                    const double chunk = std::min(targetTime - session.time(), 0.006);
                    session.advance(input, chunk, [&](const EngineState& state) {
                        const auto frames = mixer.update(state);
                        for (int i = 0; i < frames.count; ++i) {
                            if (audio_.size() < 16384) audio_.push(frames.values[i]);
                        }
                    });
                }
                const double publishInterval = std::chrono::duration<double>(now - lastPublish).count();
                if (publishInterval >= 0.012) {
                    lastPublish = now;
                    std::lock_guard lock(output_->mutex);
                    output_->telemetry = session.telemetry();
                    output_->vehicle = session.vehicleState();
                    output_->projection = session.projection();
                    output_->engine = session.engineState();
                    output_->driveline = session.drivelineWheels();
                    output_->gear = session.gear();
                    output_->totalRatio = session.driveline().config().totalRatio(session.gear());
                    output_->throughput = elapsed > 0.05
                        ? std::clamp((session.time() - simulatedStart - lead) / elapsed, 0.0, 4.0)
                        : 1.0;
                    output_->ready = true;
                }
                if (session.time() >= targetTime - 1e-9) {
                    std::unique_lock lock(input_->mutex);
                    lock.unlock();
                    Sleep(1);
                }
            }
        } catch (const std::exception& cause) {
            std::lock_guard lock(output_->mutex);
            output_->error = cause.what();
        }
    }

    Options options_;
    AudioQueue& audio_;
    std::shared_ptr<SharedInput> input_;
    std::shared_ptr<SharedOutput> output_;
    std::jthread thread_;
};

// ---------------------------------------------------------------------------
// 3D renderer
// ---------------------------------------------------------------------------
struct FrameState {
    DriveTelemetry telemetry;
    VehicleState vehicle;
    Track::Projection projection;
    EngineState engine;
    WheelDrivelineOutput driveline;
    VisualEngineInfo visual;
    Track::Surface surface;
    int gear{1};
    double totalRatio{};
    double throughput{};
    double audioLatencyMs{-1};
    std::uint64_t audioUnderruns{};
    std::uint64_t audioDrains{};
    double fps{};
    double engineAngle{};
    std::string error;
    bool ready{};
};

struct CameraSettings {
    int mode{};
    bool cutaway{};
    float orbitYaw{2.35f};
    float orbitPitch{0.34f};
    float orbitDistance{7.5f};
};

class Renderer {
public:
    Renderer(HWND window, const TrackConfig& trackConfig) : window_(window) {
        dc_ = GetDC(window_);
        PIXELFORMATDESCRIPTOR descriptor{};
        descriptor.nSize = sizeof(descriptor);
        descriptor.nVersion = 1;
        descriptor.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
        descriptor.iPixelType = PFD_TYPE_RGBA;
        descriptor.cColorBits = 32;
        descriptor.cDepthBits = 24;
        const int format = ChoosePixelFormat(dc_, &descriptor);
        if (!format || !SetPixelFormat(dc_, format, &descriptor))
            throw std::runtime_error("could not select OpenGL pixel format");
        HGLRC legacy = wglCreateContext(dc_);
        if (!legacy || !wglMakeCurrent(dc_, legacy)) throw std::runtime_error("could not start WGL");
        using CreateContext = HGLRC(WINAPI*)(HDC, HGLRC, const int*);
        const auto create = reinterpret_cast<CreateContext>(wglGetProcAddress("wglCreateContextAttribsARB"));
        if (!create) throw std::runtime_error("OpenGL 3.3 or later is required");
        const int attributes46[]{0x2091, 4, 0x2092, 6, 0x9126, 1, 0};
        const int attributes33[]{0x2091, 3, 0x2092, 3, 0x9126, 1, 0};
        HGLRC modern = create(dc_, nullptr, attributes46);
        if (!modern) modern = create(dc_, nullptr, attributes33);
        if (!modern) throw std::runtime_error("could not create a core OpenGL context");
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(legacy);
        context_ = modern;
        if (!wglMakeCurrent(dc_, context_)) throw std::runtime_error("could not activate the core OpenGL context");
        const auto swapInterval = reinterpret_cast<BOOL(WINAPI*)(int)>(wglGetProcAddress("wglSwapIntervalEXT"));
        if (swapInterval) swapInterval(0);
        const auto* rendererName = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
        const auto* versionName = reinterpret_cast<const char*>(glGetString(GL_VERSION));
        driver_ = std::string(rendererName ? rendererName : "unknown") + " | OpenGL " + (versionName ? versionName : "unknown");
        gl_ = std::make_unique<GL3>();
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        program_ = linkProgram(sceneVertexShader, sceneFragmentShader);
        skyProgram_ = linkProgram(skyVertexShader, skyFragmentShader);
        uModel_ = gl_->GetUniformLocation(program_, "uModel");
        uMVP_ = gl_->GetUniformLocation(program_, "uMVP");
        uEye_ = gl_->GetUniformLocation(program_, "uEye");
        uLight_ = gl_->GetUniformLocation(program_, "uLightDir");
        uFogColor_ = gl_->GetUniformLocation(program_, "uFogColor");
        uFogDensity_ = gl_->GetUniformLocation(program_, "uFogDensity");
        uAlpha_ = gl_->GetUniformLocation(program_, "uAlpha");
        uUnlit_ = gl_->GetUniformLocation(program_, "uUnlit");
        skyHorizon_ = gl_->GetUniformLocation(skyProgram_, "uHorizon");
        skyZenith_ = gl_->GetUniformLocation(skyProgram_, "uZenith");
        gl_->GenVertexArrays(1, &staticVao_);
        gl_->GenBuffers(1, &staticVbo_);
        gl_->GenVertexArrays(1, &dynamicVao_);
        gl_->GenBuffers(1, &dynamicVbo_);
        gl_->GenVertexArrays(1, &skyVao_);
        configureVao(staticVao_, staticVbo_);
        configureVao(dynamicVao_, dynamicVbo_);
        buildStatic(trackConfig);
        track_ = std::make_unique<Track>(trackConfig);
        config_ = VehicleConfig{};
    }
    ~Renderer() {
        if (context_) wglMakeCurrent(dc_, context_);
        if (gl_) {
            if (staticVao_) gl_->DeleteVertexArrays(1, &staticVao_);
            if (dynamicVao_) gl_->DeleteVertexArrays(1, &dynamicVao_);
            if (skyVao_) gl_->DeleteVertexArrays(1, &skyVao_);
            if (staticVbo_) gl_->DeleteBuffers(1, &staticVbo_);
            if (dynamicVbo_) gl_->DeleteBuffers(1, &dynamicVbo_);
            if (bodyVao_) gl_->DeleteVertexArrays(1, &bodyVao_);
            if (bodyVbo_) gl_->DeleteBuffers(1, &bodyVbo_);
            if (program_) gl_->DeleteProgram(program_);
            if (skyProgram_) gl_->DeleteProgram(skyProgram_);
        }
        wglMakeCurrent(nullptr, nullptr);
        if (context_) wglDeleteContext(context_);
        if (dc_) ReleaseDC(window_, dc_);
    }
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    void resize(int width, int height) {
        width_ = std::max(1, width);
        height_ = std::max(1, height);
    }

    void draw(const FrameState& frame, const CameraSettings& camera, double frameDt) {
        animate(frame, frameDt);
        glViewport(0, 0, width_, height_);
        glClearColor(skyHorizonColor_.x, skyHorizonColor_.y, skyHorizonColor_.z, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        // Sky gradient.
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        gl_->UseProgram(skyProgram_);
        gl_->Uniform3f(skyHorizon_, skyHorizonColor_.x, skyHorizonColor_.y, skyHorizonColor_.z);
        gl_->Uniform3f(skyZenith_, skyZenithColor_.x, skyZenithColor_.y, skyZenithColor_.z);
        gl_->BindVertexArray(skyVao_);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        gl_->BindVertexArray(0);
        gl_->UseProgram(program_);

        // Camera and scene matrices.
        Camera c = makeCamera(frame, camera);
        const float aspect = static_cast<float>(width_) / static_cast<float>(height_);
        const M4 projection = M4::perspective(c.fov, aspect, 0.08f, 450.0f);
        const M4 view = M4::lookAt(c.eye, c.target, c.up);
        const M4 viewProjection = projection * view;
        const V3 carPosition{static_cast<float>(frame.vehicle.x), static_cast<float>(frame.vehicle.y), static_cast<float>(frame.vehicle.z)};
        const M4 carPose = M4::pose(carPosition, frame.vehicle.orientation);
        const bool cutaway = camera.cutaway || camera.mode == 3;

        setupSceneUniforms(c.eye, viewProjection);

        // Ground and oval.
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        drawMesh(staticVao_, staticMesh_, M4::identity(), viewProjection, 1.0f, false);

        // Build per-frame car, engine, driveline, wheels and suspension meshes.
        Builder carOpaque, carTransparent, worldOpaque, worldTransparent, hud;
        buildCarDynamic(frame, carPose, carOpaque, carTransparent, worldOpaque, worldTransparent);

        // Shadow blob under the car.
        addShadow(worldTransparent, frame);

        if (!cutaway) drawMesh(bodyVao_, bodyMesh_, carPose, viewProjection, 1.0f, false);
        drawBatch(carOpaque, carPose, viewProjection, 1.0f, false);
        drawBatch(worldOpaque, M4::identity(), viewProjection, 1.0f, false);
        // Transparent pass.
        glEnable(GL_BLEND);
        glDepthMask(GL_FALSE);
        if (cutaway) drawMesh(bodyVao_, bodyMesh_, carPose, viewProjection, 0.16f, false);
        drawBatch(carTransparent, carPose, viewProjection, 1.0f, false);
        drawBatch(worldTransparent, M4::identity(), viewProjection, 1.0f, false);
        glDepthMask(GL_TRUE);
        glDisable(GL_DEPTH_TEST);

        // 2D HUD.
        drawHud(frame, camera, hud);
        const M4 ortho = M4::ortho(0.0f, static_cast<float>(width_), static_cast<float>(height_), 0.0f);
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        drawBatch(hud, M4::identity(), ortho, 1.0f, true);
        glDisable(GL_BLEND);
        glEnable(GL_DEPTH_TEST);
    }

    bool capture(const std::filesystem::path& path) {
        if (width_ < 2 || height_ < 2) return false;
        BITMAPFILEHEADER file{};
        BITMAPINFOHEADER info{};
        info.biSize = sizeof(info);
        info.biWidth = width_;
        info.biHeight = height_;
        info.biPlanes = 1;
        info.biBitCount = 24;
        info.biSizeImage = static_cast<DWORD>(((width_ * 3 + 3) & ~3) * height_);
        file.bfType = 0x4D42;
        file.bfOffBits = sizeof(file) + sizeof(info);
        file.bfSize = file.bfOffBits + info.biSizeImage;
        std::vector<char> pixels(info.biSizeImage);
        glFinish();
        glPixelStorei(GL_PACK_ALIGNMENT, 4);
        glReadBuffer(GL_BACK);
        glReadPixels(0, 0, width_, height_, GL_BGR, GL_UNSIGNED_BYTE, pixels.data());
        std::ofstream out(path, std::ios::binary);
        if (!out) return false;
        out.write(reinterpret_cast<const char*>(&file), sizeof(file));
        out.write(reinterpret_cast<const char*>(&info), sizeof(info));
        out.write(pixels.data(), static_cast<std::streamsize>(pixels.size()));
        return static_cast<bool>(out);
    }

    int width() const { return width_; }
    int height() const { return height_; }
    void swapBuffers() { SwapBuffers(dc_); }
    const std::string& driver() const { return driver_; }

private:
    struct Camera { V3 eye, target, up; float fov{1.03f}; };

    void configureVao(GLuint vao, GLuint vbo) {
        gl_->BindVertexArray(vao);
        gl_->BindBuffer(GL_ARRAY_BUFFER, vbo);
        constexpr std::size_t stride = sizeof(Vtx);
        gl_->EnableVertexAttribArray(0);
        gl_->VertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(stride), reinterpret_cast<void*>(offsetof(Vtx, p)));
        gl_->EnableVertexAttribArray(1);
        gl_->VertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(stride), reinterpret_cast<void*>(offsetof(Vtx, n)));
        gl_->EnableVertexAttribArray(2);
        gl_->VertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(stride), reinterpret_cast<void*>(offsetof(Vtx, c)));
        gl_->BindVertexArray(0);
    }

    GLuint compile(GLenum type, const char* source) {
        const GLuint shader = gl_->CreateShader(type);
        gl_->ShaderSource(shader, 1, &source, nullptr);
        gl_->CompileShader(shader);
        GLint ok{};
        gl_->GetShaderiv(shader, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[2048]{};
            gl_->GetShaderInfoLog(shader, static_cast<GLsizei>(sizeof(log)), nullptr, log);
            throw std::runtime_error(std::string("shader compile failed: ") + log);
        }
        return shader;
    }
    GLuint linkProgram(const char* vs, const char* fs) {
        const GLuint v = compile(GL_VERTEX_SHADER, vs);
        const GLuint f = compile(GL_FRAGMENT_SHADER, fs);
        const GLuint program = gl_->CreateProgram();
        gl_->AttachShader(program, v);
        gl_->AttachShader(program, f);
        gl_->LinkProgram(program);
        GLint ok{};
        gl_->GetProgramiv(program, GL_LINK_STATUS, &ok);
        if (!ok) {
            char log[2048]{};
            gl_->GetProgramInfoLog(program, static_cast<GLsizei>(sizeof(log)), nullptr, log);
            throw std::runtime_error(std::string("shader link failed: ") + log);
        }
        gl_->DeleteShader(v);
        gl_->DeleteShader(f);
        return program;
    }

    void uploadStatic(const Builder& builder) {
        staticMesh_.count = static_cast<GLsizei>(builder.vertices.size());
        gl_->BindBuffer(GL_ARRAY_BUFFER, staticVbo_);
        gl_->BufferData(GL_ARRAY_BUFFER, static_cast<std::ptrdiff_t>(builder.vertices.size() * sizeof(Vtx)),
                        builder.vertices.data(), GL_STATIC_DRAW);
        gl_->BindBuffer(GL_ARRAY_BUFFER, 0);
    }

    void buildStatic(const TrackConfig& trackConfig) {
        Builder b;
        const Color grass = rgba(0.13f, 0.27f, 0.15f);
        const Color asphalt = rgba(0.19f, 0.21f, 0.24f);
        const Color whiteLine = rgba(0.86f, 0.88f, 0.90f);
        const Color redKerb = rgba(0.74f, 0.10f, 0.10f);
        const Color whiteKerb = rgba(0.88f, 0.89f, 0.88f);
        const Color dark = rgba(0.09f, 0.10f, 0.12f);
        // Large ground plane slightly below the road.
        const float groundSpan = 420.0f;
        b.quad({-groundSpan, -groundSpan, -0.04f}, {groundSpan, -groundSpan, -0.04f},
               {groundSpan, groundSpan, -0.04f}, {-groundSpan, groundSpan, -0.04f}, grass, true);
        // Track road strip.
        Track track(trackConfig);
        const int samples = std::max(240, static_cast<int>(track.length() / 2.0));
        auto roadPoint = [&](const Track::Sample& s, double lateral, double lift) {
            const double lx = -s.tangentY;
            const double ly = s.tangentX;
            const double z = s.z + lateral * std::tan(s.banking) + lift;
            return V3{static_cast<float>(s.x + lx * lateral), static_cast<float>(s.y + ly * lateral), static_cast<float>(z)};
        };
        const double half = 0.5 * track.width();
        for (int i = 0; i < samples; ++i) {
            const double s0 = track.length() * i / samples;
            const double s1 = track.length() * (i + 1) / samples;
            const auto a = track.sample(s0), c = track.sample(s1);
            const V3 aL = roadPoint(a, half, 0.005), aR = roadPoint(a, -half, 0.005);
            const V3 cL = roadPoint(c, half, 0.005), cR = roadPoint(c, -half, 0.005);
            b.quad(aL, cL, cR, aR, asphalt, true);
            // Edge lines.
            const double lineWidth = 0.16;
            b.quad(roadPoint(a, half, 0.018), roadPoint(c, half, 0.018),
                   roadPoint(c, half - lineWidth, 0.018), roadPoint(a, half - lineWidth, 0.018), whiteLine, true);
            b.quad(roadPoint(a, -half + lineWidth, 0.018), roadPoint(c, -half + lineWidth, 0.018),
                   roadPoint(c, -half, 0.018), roadPoint(a, -half, 0.018), whiteLine, true);
            // Curbs on corners (detect tangent change).
            const auto before = track.sample(s0 - 3.0), after = track.sample(s0 + 3.0);
            const double angle = std::abs(std::atan2(before.tangentX * after.tangentY - before.tangentY * after.tangentX,
                                                     before.tangentX * after.tangentX + before.tangentY * after.tangentY));
            if (angle > 0.015) {
                const Color kerb = (i % 4 < 2) ? redKerb : whiteKerb;
                const double outer = half + 0.72, inner = half;
                b.quad(roadPoint(a, outer, 0.03), roadPoint(c, outer, 0.03),
                       roadPoint(c, inner, 0.03), roadPoint(a, inner, 0.03), kerb, true);
                b.quad(roadPoint(a, -inner, 0.03), roadPoint(c, -inner, 0.03),
                       roadPoint(c, -outer, 0.03), roadPoint(a, -outer, 0.03), kerb, true);
            }
        }
        // Start/finish checkered line.
        const auto start = track.sample(0.0);
        const V3 tangent = unit(V3{static_cast<float>(start.tangentX), static_cast<float>(start.tangentY), 0.0f});
        const V3 left = unit(V3{-tangent.y, tangent.x, 0.0f});
        const V3 center{static_cast<float>(start.x), static_cast<float>(start.y), 0.022f};
        const int squares = 16;
        for (int row = 0; row < 2; ++row) {
            for (int col = 0; col < squares; ++col) {
                const float lateral0 = -static_cast<float>(half) + static_cast<float>(col) * static_cast<float>(track.width()) / squares;
                const float lateral1 = lateral0 + static_cast<float>(track.width()) / squares;
                const float along0 = (row == 0 ? -0.6f : 0.0f);
                const float along1 = (row == 0 ? 0.0f : 0.6f);
                const Color c = ((row + col) % 2 == 0) ? rgba(0.93f, 0.93f, 0.92f) : rgba(0.05f, 0.05f, 0.06f);
                const V3 p0 = center + left * lateral0 + tangent * along0;
                const V3 p1 = center + left * lateral1 + tangent * along0;
                const V3 p2 = center + left * lateral1 + tangent * along1;
                const V3 p3 = center + left * lateral0 + tangent * along1;
                b.quad(p0, p1, p2, p3, c, true);
            }
        }
        // Start gantry: two posts outside the road and a top beam.
        const V3 leftOuter = center + left * static_cast<float>(half + 1.0);
        const V3 rightOuter = center - left * static_cast<float>(half + 1.0);
        b.box(leftOuter + V3{0, 0, 2.6f}, {0.14f, 0.14f, 2.65f}, dark);
        b.box(rightOuter + V3{0, 0, 2.6f}, {0.14f, 0.14f, 2.65f}, dark);
        const V3 topMid = (leftOuter + rightOuter) * 0.5f + V3{0, 0, 4.9f};
        const M4 beamRot = M4::identity(); // axis aligned-ish enough for the flat oval start
        b.box(topMid, {static_cast<float>(half + 1.2), 0.14f, 0.22f}, dark, beamRot);
        // A few distant low-poly trees outside the oval for depth cues.
        const std::array<std::pair<float, float>, 14> trees{{
            {-135.0f, -100.0f}, {-110.0f, -112.0f}, {-70.0f, -118.0f}, {-20.0f, -120.0f},
            {35.0f, -118.0f}, {85.0f, -112.0f}, {130.0f, -95.0f}, {145.0f, 105.0f},
            {105.0f, 122.0f}, {55.0f, 128.0f}, {0.0f, 130.0f}, {-55.0f, 126.0f},
            {-105.0f, 116.0f}, {-140.0f, 95.0f},
        }};
        for (const auto& tree : trees) {
            b.cylinder({tree.first, tree.second, 0.0f}, {tree.first, tree.second, 2.6f}, 0.22f, 0.16f, 8, rgba(0.25f, 0.18f, 0.11f));
            b.cylinder({tree.first, tree.second, 2.0f}, {tree.first, tree.second, 5.2f}, 1.5f, 0.0f, 10, rgba(0.09f, 0.26f, 0.12f));
        }
        uploadStatic(b);
        // Static car body mesh (local coordinates relative to CG).
        Builder body;
        buildCarBody(body);
        bodyMesh_.count = static_cast<GLsizei>(body.vertices.size());
        GLuint bodyVbo{};
        gl_->GenBuffers(1, &bodyVbo);
        gl_->GenVertexArrays(1, &bodyVao_);
        configureVao(bodyVao_, bodyVbo);
        gl_->BindBuffer(GL_ARRAY_BUFFER, bodyVbo);
        gl_->BufferData(GL_ARRAY_BUFFER, static_cast<std::ptrdiff_t>(body.vertices.size() * sizeof(Vtx)),
                        body.vertices.data(), GL_STATIC_DRAW);
        gl_->BindBuffer(GL_ARRAY_BUFFER, 0);
        bodyVbo_ = bodyVbo;
    }

    void addHexa(Builder& b, const V3 corners[8], Color color) {
        V3 center{};
        for (int i = 0; i < 8; ++i) center = center + corners[i];
        center = center * 0.125f;
        static const int faces[6][4] = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
        for (const auto& face : faces) {
            V3 p[4] = {corners[face[0]], corners[face[1]], corners[face[2]], corners[face[3]]};
            V3 n = unit(cross(p[1] - p[0], p[3] - p[0]));
            const V3 fc = (p[0] + p[1] + p[2] + p[3]) * 0.25f;
            if (dot(n, fc - center) < 0) n = -n;
            for (int idx : {0, 1, 2, 0, 2, 3})
                b.vertices.push_back({{p[idx].x, p[idx].y, p[idx].z}, {n.x, n.y, n.z}, {color.r, color.g, color.b, color.a}});
        }
    }

    void buildCarBody(Builder& b) {
        const Color paint = rgba(0.68f, 0.045f, 0.065f);
        const Color paintDark = rgba(0.46f, 0.025f, 0.04f);
        const Color carbon = rgba(0.055f, 0.06f, 0.07f);
        const Color glass = rgba(0.055f, 0.09f, 0.12f);
        const Color chrome = rgba(0.62f, 0.67f, 0.72f);
        const Color light = rgba(0.96f, 0.95f, 0.88f);
        const Color tail = rgba(0.95f, 0.08f, 0.08f);
        // Floor and sills.
        b.box({0.03f, 0.0f, -0.31f}, {2.02f, 0.86f, 0.065f}, carbon);
        b.box({0.0f, 0.92f, -0.29f}, {1.35f, 0.055f, 0.08f}, carbon);
        b.box({0.0f, -0.92f, -0.29f}, {1.35f, 0.055f, 0.08f}, carbon);
        // Main body hull (hexahedral prism).
        const V3 hull[8] = {
            {-2.12f, -0.89f, -0.29f}, {2.16f, -0.89f, -0.29f}, {2.16f, 0.89f, -0.29f}, {-2.12f, 0.89f, -0.29f},
            {-2.08f, -0.80f, 0.075f}, {1.62f, -0.80f, 0.075f}, {1.62f, 0.80f, 0.075f}, {-2.08f, 0.80f, 0.075f},
        };
        addHexa(b, hull, paint);
        // Tapered front hood/nose.
        const V3 nose[8] = {
            {1.20f, -0.84f, -0.28f}, {2.28f, -0.72f, -0.28f}, {2.28f, 0.72f, -0.28f}, {1.20f, 0.84f, -0.28f},
            {1.20f, -0.81f, 0.09f}, {2.20f, -0.58f, 0.01f}, {2.20f, 0.58f, 0.01f}, {1.20f, 0.81f, 0.09f},
        };
        addHexa(b, nose, paint);
        // Rear engine deck and haunches.
        const V3 deck[8] = {
            {-2.16f, -0.87f, -0.28f}, {-0.62f, -0.85f, -0.28f}, {-0.62f, 0.85f, -0.28f}, {-2.16f, 0.87f, -0.28f},
            {-2.04f, -0.72f, 0.16f}, {-0.62f, -0.76f, 0.17f}, {-0.62f, 0.76f, 0.17f}, {-2.04f, 0.72f, 0.16f},
        };
        addHexa(b, deck, paintDark);
        // Cabin/glasshouse.
        const V3 cabin[8] = {
            {-0.64f, -0.78f, 0.075f}, {0.88f, -0.78f, 0.075f}, {0.88f, 0.78f, 0.075f}, {-0.64f, 0.78f, 0.075f},
            {-0.42f, -0.56f, 0.43f}, {0.10f, -0.52f, 0.42f}, {0.10f, 0.52f, 0.42f}, {-0.42f, 0.56f, 0.43f},
        };
        addHexa(b, cabin, glass);
        // Roof panel and pillars.
        const V3 roof[8] = {
            {-0.44f, -0.55f, 0.425f}, {0.12f, -0.51f, 0.415f}, {0.12f, 0.51f, 0.415f}, {-0.44f, 0.55f, 0.425f},
            {-0.42f, -0.50f, 0.455f}, {0.08f, -0.47f, 0.445f}, {0.08f, 0.47f, 0.445f}, {-0.42f, 0.50f, 0.455f},
        };
        addHexa(b, roof, carbon);
        for (float side : {-1.0f, 1.0f}) {
            // Side blade / intake behind the door.
            const V3 sidePanel[8] = {
                {-0.52f, side * 0.86f, -0.10f}, {0.2f, side * 0.86f, -0.10f}, {0.2f, side * 0.90f, -0.10f}, {-0.52f, side * 0.90f, -0.10f},
                {-0.52f, side * 0.83f, 0.16f}, {0.2f, side * 0.82f, 0.16f}, {0.2f, side * 0.89f, 0.16f}, {-0.52f, side * 0.87f, 0.16f},
            };
            addHexa(b, sidePanel, carbon);
            // Side intake opening.
            b.box({-0.62f, side * 0.86f, -0.01f}, {0.055f, 0.035f, 0.13f}, carbon);
            // Headlight.
            b.box({2.02f, side * 0.62f, 0.02f}, {0.16f, 0.16f, 0.035f}, light);
            // Mirror.
            b.box({0.55f, side * 0.94f, 0.13f}, {0.075f, 0.10f, 0.045f}, paint);
        }
        // Front splitter, rear diffuser, spoiler, lights and exhaust tips.
        b.box({2.18f, 0.0f, -0.285f}, {0.17f, 0.80f, 0.025f}, carbon);
        b.box({-2.15f, 0.0f, -0.275f}, {0.16f, 0.78f, 0.04f}, carbon);
        for (int i = -3; i <= 3; ++i)
            b.box({-2.18f, i * 0.20f, -0.22f}, {0.10f, 0.018f, 0.075f}, carbon);
        b.box({-1.98f, 0.0f, 0.275f}, {0.18f, 0.77f, 0.025f}, carbon);
        b.box({-2.10f, 0.0f, 0.265f}, {0.04f, 0.70f, 0.045f}, paintDark);
        b.box({-2.13f, 0.0f, 0.03f}, {0.025f, 0.58f, 0.035f}, tail);
        for (float side : {-1.0f, 1.0f}) {
            b.cylinder({-2.16f, side * 0.27f, -0.18f}, {-2.28f, side * 0.27f, -0.18f}, 0.055f, 0.06f, 10, chrome);
            b.cylinder({-2.28f, side * 0.27f, -0.18f}, {-2.31f, side * 0.27f, -0.18f}, 0.06f, 0.06f, 10, carbon);
            b.box({-1.98f, side * 0.84f, -0.17f}, {0.38f, 0.06f, 0.035f}, carbon);
        }
        // Engine bay venting / cover shape.
        b.box({-1.48f, 0.0f, 0.175f}, {0.38f, 0.46f, 0.015f}, carbon);
        for (int i = 0; i < 4; ++i)
            b.box({-1.80f + i * 0.20f, 0.0f, 0.183f}, {0.02f, 0.38f, 0.006f}, rgba(0.18f, 0.20f, 0.22f));
        // Interior: dashboard, seats, steering wheel, center tunnel.
        b.box({0.52f, 0.0f, 0.18f}, {0.13f, 0.70f, 0.10f}, carbon);
        b.box({0.0f, 0.0f, 0.09f}, {0.42f, 0.10f, 0.10f}, carbon);
        for (float side : {-0.36f, 0.36f}) {
            b.box({-0.22f, side, 0.02f}, {0.16f, 0.20f, 0.15f}, carbon);
            b.box({-0.43f, side, 0.25f}, {0.06f, 0.19f, 0.24f}, rgba(0.07f, 0.08f, 0.09f));
        }
        // Steering wheel rim (left-hand drive, left side = +y).
        b.cylinder({0.28f, 0.36f, 0.12f}, {0.33f, 0.36f, 0.12f}, 0.016f, 0.016f, 8, carbon);
        for (int i = 0; i < 12; ++i) {
            const float t0 = 6.2831853f * i / 12.0f, t1 = 6.2831853f * (i + 1) / 12.0f;
            const V3 p0{0.33f, 0.36f + 0.165f * std::cos(t0), 0.12f + 0.165f * std::sin(t0)};
            const V3 p1{0.33f, 0.36f + 0.165f * std::cos(t1), 0.12f + 0.165f * std::sin(t1)};
            b.cylinder(p0, p1, 0.022f, 0.022f, 6, carbon);
        }
    }

    void setupSceneUniforms(V3 eye, const M4& viewProjection) {
        (void)viewProjection;
        gl_->UseProgram(program_);
        const V3 light = unit(V3{0.45f, -0.55f, 0.78f});
        gl_->Uniform3f(uLight_, light.x, light.y, light.z);
        gl_->Uniform3f(uEye_, eye.x, eye.y, eye.z);
        gl_->Uniform3f(uFogColor_, skyHorizonColor_.x, skyHorizonColor_.y, skyHorizonColor_.z);
        gl_->Uniform1f(uFogDensity_, 0.0028f);
        gl_->Uniform1i(uUnlit_, 0);
    }

    struct MeshInfo { GLsizei count{}; };

    void drawMesh(GLuint vao, const MeshInfo& mesh, const M4& model, const M4& vp, float alpha, bool unlit) {
        if (!mesh.count) return;
        gl_->BindVertexArray(vao);
        gl_->UseProgram(program_);
        const M4 mvp = vp * model;
        gl_->UniformMatrix4fv(uModel_, 1, GL_FALSE, model.m);
        gl_->UniformMatrix4fv(uMVP_, 1, GL_FALSE, mvp.m);
        gl_->Uniform1f(uAlpha_, alpha);
        gl_->Uniform1i(uUnlit_, unlit ? 1 : 0);
        glDrawArrays(GL_TRIANGLES, 0, mesh.count);
        gl_->BindVertexArray(0);
    }
    void drawBatch(Builder& builder, const M4& model, const M4& vp, float alpha, bool unlit) {
        if (builder.vertices.empty()) return;
        gl_->BindVertexArray(dynamicVao_);
        gl_->BindBuffer(GL_ARRAY_BUFFER, dynamicVbo_);
        gl_->BufferData(GL_ARRAY_BUFFER, static_cast<std::ptrdiff_t>(builder.vertices.size() * sizeof(Vtx)),
                        builder.vertices.data(), GL_DYNAMIC_DRAW);
        gl_->UseProgram(program_);
        const M4 mvp = vp * model;
        gl_->UniformMatrix4fv(uModel_, 1, GL_FALSE, model.m);
        gl_->UniformMatrix4fv(uMVP_, 1, GL_FALSE, mvp.m);
        gl_->Uniform1f(uAlpha_, alpha);
        gl_->Uniform1i(uUnlit_, unlit ? 1 : 0);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(builder.vertices.size()));
        gl_->BindVertexArray(0);
    }

    Camera makeCamera(const FrameState& frame, const CameraSettings& camera) {
        const V3 carPos{static_cast<float>(frame.vehicle.x), static_cast<float>(frame.vehicle.y), static_cast<float>(frame.vehicle.z)};
        const Quat& q = frame.vehicle.orientation;
        auto local = [&](Vec3 v) { return carPos + toV3(q.rotate(v)); };
        Camera result;
        if (camera.mode == 1) {
            // Cockpit/hood camera just ahead of the windshield so the opaque
            // procedural shell does not block the road view.
            const V3 eye = local({0.92, 0.33, 0.25});
            const V3 forward = toV3(q.rotate({1.0, 0.0, -0.055}));
            result.eye = eye;
            result.target = eye + forward;
            result.up = toV3(q.rotate({0.0, 0.0, 1.0}));
            result.fov = 1.05f;
            return result;
        }
        if (camera.mode == 2) {
            // Free orbit around the car; mouse adjusts yaw/pitch and wheel distance.
            const V3 target = carPos + V3{0, 0, 0.15f};
            const float cp = std::cos(camera.orbitPitch), sp = std::sin(camera.orbitPitch);
            const V3 offset{std::cos(camera.orbitYaw) * cp, std::sin(camera.orbitYaw) * cp, sp};
            result.eye = target + offset * camera.orbitDistance;
            result.target = target;
            result.up = {0, 0, 1};
            return result;
        }
        if (camera.mode == 3) {
            // Engine bay / cutaway inspection camera.
            const V3 target = local({-0.72, 0.0, 0.0});
            result.eye = local({-1.55, -1.5, 1.05});
            result.target = target;
            result.up = {0, 0, 1};
            result.fov = 0.88f;
            return result;
        }
        // Chase camera with gentle smoothing.
        const V3 desired = local({-6.2, 0.0, 2.15});
        const V3 lookTarget = local({1.6, 0.0, 0.60});
        if (!cameraInitialized_) {
            smoothedEye_ = desired;
            smoothedTarget_ = lookTarget;
            cameraInitialized_ = true;
        }
        const float blend = 0.16f;
        smoothedEye_ = smoothedEye_ + (desired - smoothedEye_) * blend;
        smoothedTarget_ = smoothedTarget_ + (lookTarget - smoothedTarget_) * blend;
        result.eye = smoothedEye_;
        result.target = smoothedTarget_;
        result.up = {0, 0, 1};
        return result;
    }

    void animate(const FrameState& frame, double dt) {
        const double clamped = std::clamp(dt, 0.0, 0.05);
        for (int i = 0; i < 4; ++i) {
            const auto index = static_cast<std::size_t>(i);
            visualWheelAngle_[index] += frame.vehicle.wheelOmega[index] * clamped;
        }
        visualFrame_ = frame;
    }

    void addShadow(Builder& b, const FrameState& frame) {
        const float x = static_cast<float>(frame.vehicle.x);
        const float y = static_cast<float>(frame.vehicle.y);
        const float z = static_cast<float>(frame.vehicle.z - config_.cgHeight) + 0.025f;
        const float yaw = static_cast<float>(frame.vehicle.yaw);
        const float c = std::cos(yaw), s = std::sin(yaw);
        const Color shadow{0.02f, 0.025f, 0.03f, 0.30f};
        const int segments = 20;
        const float rx = 2.35f, ry = 1.12f;
        for (int i = 0; i < segments; ++i) {
            const float a0 = 6.2831853f * i / segments, a1 = 6.2831853f * (i + 1) / segments;
            auto pt = [&](float a) {
                const float lx = rx * std::cos(a), ly = ry * std::sin(a);
                return V3{x + c * lx - s * ly, y + s * lx + c * ly, z};
            };
            b.vertex({x, y, z}, {0, 0, 1}, shadow);
            b.vertex(pt(a0), {0, 0, 1}, shadow);
            b.vertex(pt(a1), {0, 0, 1}, shadow);
        }
    }

    void buildCarDynamic(const FrameState& frame, const M4& carPose, Builder& carOpaque, Builder& carTransparent,
                         Builder& worldOpaque, Builder& worldTransparent) {
        (void)carPose;
        (void)worldTransparent;
        const VehicleState& vehicle = frame.vehicle;
        const VehicleConfig& cfg = config_;
        const double engineAngle = frame.engine.angle + frame.engine.omega * 0.004;
        const double camIntake = frame.engine.intakeCamOffset;
        const double camExhaust = frame.engine.exhaustCamOffset;

        // --- Suspension and wheel-local positions (car local coordinates) ---
        const Quat inverse = vehicle.orientation.conjugate();
        const Vec3 carPos{vehicle.x, vehicle.y, vehicle.z};
        std::array<Vec3, 4> cornerLocal{};
        std::array<Vec3, 4> wheelCenterWorld{};
        std::array<Vec3, 4> wheelLocal{};
        for (int i = 0; i < 4; ++i) {
            const auto index = static_cast<std::size_t>(i);
            const double lx = i < 2 ? cfg.cgToFront : -cfg.cgToRear;
            const double ly = (i == frontLeft || i == rearLeft) ? 0.5 * cfg.trackWidth : -0.5 * cfg.trackWidth;
            cornerLocal[index] = {lx, ly, 0.0};
            const Vec3 mountWorld = carPos + vehicle.orientation.rotate(cornerLocal[index]);
            wheelCenterWorld[index] = {mountWorld.x, mountWorld.y, vehicle.wheelHeight[index]};
            wheelLocal[index] = inverse.rotate(wheelCenterWorld[index] - carPos);
        }

        // --- Engine internals (car local) ---
        const V3 engineOrigin{-0.72f, 0.0f, -0.08f};
        const auto& info = frame.visual;
        const float crankRadius = static_cast<float>(info.stroke * 0.5);
        if (info.valid && info.count > 0) {
            const float bore = 0.0845f;
            const float rodF = static_cast<float>(info.rod);
            const float strokeF = static_cast<float>(info.stroke);
            const Color alloy = rgba(0.56f, 0.61f, 0.66f);
            const Color steel = rgba(0.36f, 0.40f, 0.45f);
            const Color dark = rgba(0.10f, 0.11f, 0.13f);
            const Color bronze = rgba(0.65f, 0.45f, 0.22f);
            const Color pistonColor = rgba(0.72f, 0.76f, 0.80f);
            // Crank shaft and counterweights.
            const float crankX0 = engineOrigin.x - 0.21f, crankX1 = engineOrigin.x + 0.21f;
            carOpaque.cylinder({crankX0, engineOrigin.y, engineOrigin.z}, {crankX1, engineOrigin.y, engineOrigin.z},
                               0.028f, 0.028f, 12, steel);
            const M4 crankRot = M4::rotX(static_cast<float>(engineAngle));
            for (int i = 0; i < 4; ++i) {
                const float x = engineOrigin.x - 0.145f + 0.095f * i;
                carOpaque.box({x, engineOrigin.y, engineOrigin.z}, {0.022f, 0.052f, 0.020f}, steel, crankRot);
            }
            for (int i = 0; i < info.count && i < 16; ++i) {
                const int bank = static_cast<int>(std::round(info.bankAngleCyl[i] / (info.bankAngle * 0.5 * degrees)));
                (void)bank;
                const float rot = static_cast<float>(info.bankAngleCyl[i]);
                const V3 axis{0.0f, std::sin(rot), std::cos(rot)};
                const V3 side{0.0f, std::cos(rot), -std::sin(rot)};
                const V3 base{engineOrigin.x + static_cast<float>(info.station[i]), engineOrigin.y, engineOrigin.z};
                const double local = engineAngle - info.phase[i];
                const double across = crankRadius * std::sin(local);
                const double rodProjection = std::sqrt(std::max(0.0, static_cast<double>(rodF * rodF) - across * across));
                const float pinAlong = static_cast<float>(crankRadius * std::cos(local) + rodProjection);
                const float journalAlong = static_cast<float>(crankRadius * std::cos(local));
                const float journalAcross = static_cast<float>(across);
                const V3 pin = base + axis * pinAlong;
                const V3 crankPin = base + axis * journalAlong + side * journalAcross;
                // Cylinder liner sleeve (semi-transparent so the piston is visible).
                carTransparent.cylinder(base + axis * 0.055f, base + axis * 0.245f, bore * 0.52f, bore * 0.52f, 14,
                                        rgba(0.48f, 0.54f, 0.60f, 0.30f), false);
                // Piston and connecting rod.
                carOpaque.cylinder(pin - axis * 0.020f, pin + axis * 0.030f, bore * 0.46f, bore * 0.46f, 12, pistonColor);
                carOpaque.cylinder(crankPin, pin, 0.011f, 0.011f, 8, alloy);
                carOpaque.cylinder(crankPin - V3{0.012f, 0, 0}, crankPin + V3{0.012f, 0, 0}, 0.020f, 0.020f, 10, steel);
                // Camshafts and lobes above each bank.
                const V3 camBase = base + axis * 0.275f;
                for (int cam = -1; cam <= 1; cam += 2) {
                    const auto& timing = cam < 0 ? info.intake : info.exhaust;
                    const double offsetAngle = cam < 0 ? camIntake : camExhaust;
                    const V3 camLine = camBase + side * (static_cast<float>(cam) * bore * 0.25f);
                    if (i == 0 || (i > 0 && info.phase[i] == info.phase[i])) {
                        // Draw one short shaft segment per cylinder, rotated by cam phase.
                        const float camPhase = static_cast<float>(0.5 * (engineAngle - offsetAngle
                            - (timing.open + timing.close) * 0.5 * degrees));
                        const V3 lobeOffset = axis * (0.006f * std::cos(camPhase)) + side * (0.006f * std::sin(camPhase));
                        carOpaque.cylinder(camLine - V3{0.044f, 0, 0} + lobeOffset,
                                           camLine + V3{0.044f, 0, 0} + lobeOffset, 0.011f, 0.011f, 8, bronze);
                        carOpaque.cylinder(camLine - V3{0.048f, 0, 0}, camLine + V3{0.048f, 0, 0}, 0.007f, 0.007f, 6, steel);
                    }
                    // Valves (2 per cam side, 4 per cylinder) moved by the real valve-lift profile.
                    const double localValve = local - offsetAngle;
                    const double t = ((localValve - timing.open * degrees) / ((timing.close - timing.open) * degrees));
                    double wrapped = t - std::floor(t);
                    const double lift = (t >= 0 && t < 1) ? timing.lift * std::max(0.0, std::pow(std::sin(pi * wrapped), 2)) : 0.0;
                    for (int v = 0; v < 2; ++v) {
                        const float sideSign = v == 0 ? -1.0f : 1.0f;
                        const V3 stem = base + axis * (0.292f - static_cast<float>(lift) * 1.6f)
                            + side * (sideSign * bore * 0.19f + static_cast<float>(cam) * bore * 0.12f);
                        carOpaque.cylinder(stem - axis * 0.010f, stem + axis * 0.060f, 0.0035f, 0.0035f, 5, steel);
                        carOpaque.cylinder(stem - axis * 0.010f, stem + axis * 0.002f,
                                           static_cast<float>(timing.diameter) * 0.5f,
                                           static_cast<float>(timing.diameter) * 0.5f, 8,
                                           cam < 0 ? alloy : bronze);
                    }
                }
            }
            // Engine bank blocks as translucent silhouettes.
            for (float sideSign : {-1.0f, 1.0f}) {
                const float rot = sideSign * 0.5f * static_cast<float>(info.bankAngle * degrees);
                const V3 axis{0.0f, std::sin(rot), std::cos(rot)};
                const V3 bankCenter = engineOrigin + axis * 0.15f;
                carTransparent.box({bankCenter.x, bankCenter.y, bankCenter.z}, {0.185f, 0.070f, 0.115f},
                                   rgba(0.28f, 0.31f, 0.35f, 0.24f), M4::rotX(rot));
                carTransparent.box({bankCenter.x, bankCenter.y + axis.y * 0.09f, bankCenter.z + axis.z * 0.09f},
                                   {0.195f, 0.080f, 0.028f}, rgba(0.40f, 0.44f, 0.48f, 0.26f), M4::rotX(rot));
            }
            // Intake plenum in the valley and exhaust runners.
            carOpaque.box({engineOrigin.x, 0.0f, 0.115f}, {0.16f, 0.12f, 0.035f}, rgba(0.24f, 0.26f, 0.29f));
            for (float sideSign : {-1.0f, 1.0f}) {
                carOpaque.cylinder({engineOrigin.x - 0.16f, sideSign * 0.22f, -0.02f},
                                   {engineOrigin.x - 0.26f, sideSign * 0.30f, -0.15f}, 0.022f, 0.022f, 8, bronze);
                carOpaque.cylinder({engineOrigin.x - 0.26f, sideSign * 0.30f, -0.15f},
                                   {-1.95f, sideSign * 0.27f, -0.19f}, 0.024f, 0.026f, 8, bronze);
            }
        }
        // --- Driveline: gearbox, propshaft, differentials, halfshafts ---
        {
            const Color casing = rgba(0.30f, 0.33f, 0.37f, 0.22f);
            const Color gearMetal = rgba(0.65f, 0.68f, 0.72f);
            const Color shaftMetal = rgba(0.42f, 0.45f, 0.49f);
            const Color red = rgba(0.82f, 0.18f, 0.12f);
            // Transaxle casing behind the engine and gear set.
            carTransparent.box({-1.00f, 0.0f, -0.08f}, {0.13f, 0.21f, 0.20f}, casing);
            const double ratio = std::abs(frame.totalRatio) > 1e-3 ? std::abs(frame.totalRatio) : 1.0;
            const double inputGearAngle = engineAngle * 0.8;
            const double outputGearAngle = engineAngle / std::max(1.0, ratio);
            // Two meshing gears on parallel shafts, visible in cutaway.
            auto drawGear = [&](float x, float radius, double angle) {
                carOpaque.cylinder({x - 0.025f, 0.0f, -0.08f + radius * 0.0f}, {x + 0.025f, 0.0f, -0.08f},
                                   radius, radius, 20, gearMetal);
                const M4 rot = M4::rotX(static_cast<float>(angle));
                for (int tooth = 0; tooth < 14; ++tooth) {
                    const float a = 6.2831853f * tooth / 14.0f;
                    const V3 offset{0.0f, std::cos(a) * radius, std::sin(a) * radius};
                    carOpaque.box(offset + V3{x, 0.0f, -0.08f}, {0.022f, 0.014f, 0.018f}, gearMetal, rot);
                }
                carOpaque.box({x, 0.0f, -0.08f}, {0.032f, 0.020f, radius * 0.72f}, red, rot);
            };
            drawGear(-0.955f, 0.085f, inputGearAngle);
            drawGear(-1.05f, 0.060f, outputGearAngle);
            // Rear differential housing and halfshafts to rear wheels.
            const V3 rearDiff{-1.14f, 0.0f, -0.12f};
            carOpaque.cylinder(rearDiff + V3{0, -0.11f, 0}, rearDiff + V3{0, 0.11f, 0}, 0.105f, 0.105f, 16, shaftMetal);
            carOpaque.box(rearDiff, {0.13f, 0.085f, 0.11f}, casing);
            // Front differential and propshaft.
            const V3 frontDiff{static_cast<float>(cfg.cgToFront), 0.0f, -0.19f};
            carOpaque.cylinder(frontDiff + V3{0, -0.09f, 0}, frontDiff + V3{0, 0.09f, 0}, 0.085f, 0.085f, 14, shaftMetal);
            carOpaque.box(frontDiff, {0.10f, 0.07f, 0.09f}, casing);
            const V3 propA{-0.88f, 0.0f, -0.16f}, propB{frontDiff.x - 0.09f, 0.0f, -0.19f};
            carOpaque.cylinder(propA, propB, 0.026f, 0.026f, 10, shaftMetal);
            const M4 propRot = M4::rotX(static_cast<float>(engineAngle / std::max(1.0, ratio)));
            const V3 propMid = (propA + propB) * 0.5f;
            carOpaque.box(propMid, {length(propB - propA) * 0.45f, 0.032f, 0.010f}, red, propRot);
            auto drawHalfshaft = [&](V3 hub, V3 diffSide, float wheelAngle) {
                carOpaque.cylinder(diffSide, hub, 0.024f, 0.024f, 8, shaftMetal);
                const V3 mid = (diffSide + hub) * 0.5f;
                const M4 rot = M4::rotY(wheelAngle);
                carOpaque.box(mid, {length(hub - diffSide) * 0.42f, 0.031f, 0.009f}, red, rot);
            };
            for (int i = 2; i < 4; ++i) {
                const auto index = static_cast<std::size_t>(i);
                const double sign = (i == rearLeft) ? 1.0 : -1.0;
                drawHalfshaft(toV3(wheelLocal[index]) - V3{0, static_cast<float>(sign) * 0.12f, 0},
                              rearDiff + V3{0, static_cast<float>(sign) * 0.10f, 0},
                              static_cast<float>(visualWheelAngle_[index]));
            }
            for (int i = 0; i < 2; ++i) {
                const auto index = static_cast<std::size_t>(i);
                const double sign = (i == frontLeft) ? 1.0 : -1.0;
                drawHalfshaft(toV3(wheelLocal[index]) - V3{0, static_cast<float>(sign) * 0.12f, 0},
                              frontDiff + V3{0, static_cast<float>(sign) * 0.08f, 0},
                              static_cast<float>(visualWheelAngle_[index]));
            }
        }
        // --- Suspension arms, dampers, springs and steering links (car local) ---
        {
            const Color armColor = rgba(0.22f, 0.24f, 0.27f);
            const Color springColor = rgba(0.92f, 0.66f, 0.10f);
            const Color damperColor = rgba(0.42f, 0.45f, 0.49f);
            for (int i = 0; i < 4; ++i) {
                const auto index = static_cast<std::size_t>(i);
                const double side = (i == frontLeft || i == rearLeft) ? 1.0 : -1.0;
                const V3 hub = toV3(wheelLocal[index]);
                const V3 lowerOuter = hub + V3{0, static_cast<float>(-side) * 0.12f, -0.10f};
                const V3 upperOuter = hub + V3{0, static_cast<float>(-side) * 0.10f, 0.10f};
                const float innerY = static_cast<float>(side) * 0.30f;
                const V3 lowerFront{hub.x + 0.20f, innerY, -0.25f};
                const V3 lowerRear{hub.x - 0.20f, innerY, -0.25f};
                const V3 upperFront{hub.x + 0.16f, innerY, 0.02f};
                const V3 upperRear{hub.x - 0.16f, innerY, 0.02f};
                carOpaque.cylinder(lowerFront, lowerOuter, 0.018f, 0.018f, 6, armColor);
                carOpaque.cylinder(lowerRear, lowerOuter, 0.018f, 0.018f, 6, armColor);
                carOpaque.cylinder(upperFront, upperOuter, 0.016f, 0.016f, 6, armColor);
                carOpaque.cylinder(upperRear, upperOuter, 0.016f, 0.016f, 6, armColor);
                // Upright between ball joints and hub.
                carOpaque.cylinder(lowerOuter, upperOuter, 0.022f, 0.022f, 6, damperColor);
                // Coilover from lower arm to chassis top mount.
                const V3 lowerMount = lowerOuter + V3{0, static_cast<float>(side) * 0.10f, 0.025f};
                const V3 topMount{hub.x, static_cast<float>(side) * 0.62f, -0.02f};
                carOpaque.cylinder(lowerMount, topMount, 0.026f, 0.026f, 8, damperColor);
                carOpaque.helix(lowerMount, topMount, 0.046f, 6.0f, springColor, 0.008f, 46);
                if (i < 2) {
                    const V3 rack{hub.x + 0.10f, static_cast<float>(side) * 0.34f, -0.20f};
                    carOpaque.cylinder(rack, lowerOuter + V3{0.06f, 0, 0.04f}, 0.015f, 0.015f, 6, armColor);
                }
            }
        }
        // --- Wheels (world coordinates) ---
        {
            const Color tire = rgba(0.045f, 0.047f, 0.052f);
            const Color rim = rgba(0.64f, 0.68f, 0.72f);
            const Color rimDark = rgba(0.18f, 0.20f, 0.23f);
            const Color disc = rgba(0.58f, 0.61f, 0.64f);
            const Color caliper = rgba(0.82f, 0.16f, 0.10f);
            for (int i = 0; i < 4; ++i) {
                const auto index = static_cast<std::size_t>(i);
                const V3 center = toV3(wheelCenterWorld[index]);
                const float yaw = static_cast<float>(vehicle.yaw);
                const float steer = i < 2 ? static_cast<float>(vehicle.steerAngle) : 0.0f;
                const float camber = static_cast<float>(vehicle.camber[index]);
                const M4 upright = M4::translation(center) * M4::rotZ(yaw + steer) * M4::rotX(camber);
                const M4 spin = M4::rotY(static_cast<float>(visualWheelAngle_[index]));
                const M4 wheelTransform = upright * spin;
                const float radius = static_cast<float>(cfg.tire.radius);
                const float width = 0.27f;
                // Save/apply transform for wheel meshes.
                const M4 saved = worldOpaque.model;
                const bool savedIdentity = worldOpaque.identityModel;
                worldOpaque.setModel(wheelTransform);
                worldOpaque.cylinder({0, -width * 0.5f, 0}, {0, width * 0.5f, 0}, radius, radius, 24, tire);
                // Tread grooves as dark rings / sidewall detail.
                worldOpaque.cylinder({0, -width * 0.52f, 0}, {0, -width * 0.5f, 0}, radius * 0.98f, radius * 0.98f, 24, rgba(0.025f, 0.027f, 0.03f));
                worldOpaque.cylinder({0, width * 0.5f, 0}, {0, width * 0.52f, 0}, radius * 0.98f, radius * 0.98f, 24, rgba(0.025f, 0.027f, 0.03f));
                // Rim barrel and spokes.
                worldOpaque.cylinder({0, -width * 0.43f, 0}, {0, width * 0.43f, 0}, radius * 0.64f, radius * 0.64f, 22, rimDark, false);
                worldOpaque.cylinder({0, width * 0.40f, 0}, {0, width * 0.46f, 0}, radius * 0.66f, radius * 0.66f, 22, rim);
                for (int spoke = 0; spoke < 5; ++spoke) {
                    const float a = 6.2831853f * spoke / 5.0f;
                    const M4 spokeAlign = M4::rotY(a);
                    worldOpaque.box({0.0f, width * 0.44f, 0.0f}, {0.022f, 0.012f, radius * 0.64f}, rim, M4::rotY(a));
                }
                worldOpaque.cylinder({0, width * 0.42f, 0}, {0, width * 0.48f, 0}, radius * 0.18f, radius * 0.18f, 12, rim);
                // Brake disc spins with the wheel; caliper is fixed to the upright.
                worldOpaque.cylinder({0, -0.025f, 0}, {0, 0.015f, 0}, radius * 0.56f, radius * 0.56f, 20, disc);
                worldOpaque.setModel(upright);
                worldOpaque.box({0.0f, 0.0f, radius * 0.55f}, {0.07f, 0.09f, 0.055f}, caliper);
                worldOpaque.model = saved;
                worldOpaque.identityModel = savedIdentity;
            }
        }
    }

    void drawHud(const FrameState& frame, const CameraSettings& camera, Builder& b) {
        const float width = static_cast<float>(width_);
        const float height = static_cast<float>(height_);
        const float sidebar = 336.0f;
        const float sx = width - sidebar;
        const float s = 2.0f; // pixel scale for 5x7 font
        const Color panel{0.045f, 0.06f, 0.075f, 0.86f};
        const Color white{0.90f, 0.95f, 0.98f, 1.0f};
        const Color muted{0.55f, 0.64f, 0.72f, 1.0f};
        const Color accent{0.34f, 0.88f, 0.80f, 1.0f};
        const Color amber{0.97f, 0.67f, 0.36f, 1.0f};
        const Color blue{0.43f, 0.67f, 0.96f, 1.0f};
        const Color barBack{0.16f, 0.22f, 0.28f, 1.0f};
        addRect(b, sx, 0, sidebar, height, panel);
        addRect(b, sx, 0, 2, height, rgba(0.22f, 0.31f, 0.38f, 1.0f));
        float y = 22.0f;
        auto line = [&](const std::string& label, const std::string& value, Color valueColor) {
            addText(b, sx + 18, y, s, label, muted);
            if (!value.empty()) addText(b, sx + sidebar - 18 - textWidth(value, s), y, s, value, valueColor);
            y += 22.0f;
        };
        auto heading = [&](const std::string& text, Color color) {
            addText(b, sx + 18, y, 2.5f, text, color);
            y += 30.0f;
        };
        addText(b, sx + 18, y, 3.0f, "KINETRA DRIVE", white);
        y += 34.0f;
        addText(b, sx + 18, y, 2.0f, "3D 14-DOF / AWD V8", accent);
        y += 34.0f;
        // Speed and gear.
        addText(b, sx + 18, y - 4, 5.0f, fixed(frame.telemetry.speedKmh, 1), white);
        addText(b, sx + sidebar - 82, y + 18, 2.0f, "KM/H", muted);
        y += 48.0f;
        line("GEAR", frame.gear > 0 ? std::to_string(frame.gear)
             : frame.gear == 0 ? std::string("N") : std::string("R"), accent);
        line("RPM", fixed(frame.telemetry.rpm), white);
        addRect(b, sx + 18, y, sidebar - 36, 8, barBack);
        addRect(b, sx + 18, y, (sidebar - 36) * std::clamp(static_cast<float>(frame.telemetry.rpm / 8500.0), 0.0f, 1.0f), 8,
                frame.telemetry.rpm > 7200 ? amber : accent);
        y += 20.0f;
        auto bar = [&](const std::string& label, double value, Color color) {
            addText(b, sx + 18, y, s, label, muted);
            addRect(b, sx + 112, y + 3, sidebar - 132, 9, barBack);
            addRect(b, sx + 112, y + 3, (sidebar - 132) * std::clamp(static_cast<float>(value), 0.0f, 1.0f), 9, color);
            y += 22.0f;
        };
        bar("THR", frame.telemetry.throttle, accent);
        bar("BRK", frame.telemetry.brake, amber);
        bar("CLU", frame.telemetry.clutch, blue);
        // Steer centered bar.
        addText(b, sx + 18, y, s, "STEER", muted);
        const float center = sx + 112 + (sidebar - 132) * 0.5f;
        addRect(b, sx + 112, y + 3, sidebar - 132, 9, barBack);
        const float steerW = (sidebar - 132) * 0.5f * std::clamp(static_cast<float>(frame.telemetry.steer), -1.0f, 1.0f);
        addRect(b, std::min(center, center + steerW), y + 3, std::abs(steerW) + 2.0f, 9, blue);
        y += 32.0f;
        addRect(b, sx + 18, y, sidebar - 36, 1, rgba(0.20f, 0.28f, 0.34f, 1.0f));
        y += 12.0f;
        line("LAP", std::to_string(frame.telemetry.laps), white);
        line("CURRENT", fixed(frame.telemetry.lapTime, 2) + " S", white);
        line("BEST", frame.telemetry.bestLapTime > 0 ? fixed(frame.telemetry.bestLapTime, 2) + " S" : "--", accent);
        line("LAST", frame.telemetry.lastLapTime > 0 ? fixed(frame.telemetry.lastLapTime, 2) + " S" : "--", white);
        y += 4.0f;
        addRect(b, sx + 18, y, sidebar - 36, 1, rgba(0.20f, 0.28f, 0.34f, 1.0f));
        y += 12.0f;
        addText(b, sx + 18, y, s, frame.telemetry.offTrack ? "OFF TRACK - LOW GRIP" : "TRACK LIMITS OK",
                frame.telemetry.offTrack ? amber : accent);
        y += 22.0f;
        if (frame.telemetry.wrongWay) { addText(b, sx + 18, y, s, "WRONG WAY", amber); y += 22.0f; }
        if (frame.telemetry.stalled) { addText(b, sx + 18, y, s, "STALLED - PRESS R", amber); y += 22.0f; }
        else if (!frame.telemetry.engineRunning) { addText(b, sx + 18, y, s, "STARTING ENGINE", muted); y += 22.0f; }
        else { addText(b, sx + 18, y, s, "ENGINE RUNNING", accent); y += 22.0f; }
        // Physics debug panel: body attitude and per-wheel loads/suspension.
        heading("PHYSICS", muted);
        line("ROLL/PITCH", fixed(frame.vehicle.roll / degrees, 1) + " / " + fixed(frame.vehicle.pitch / degrees, 1) + " DEG", white);
        std::string loads = "FL " + fixed(frame.vehicle.normalLoad[0] / 1000.0, 1) + " FR " + fixed(frame.vehicle.normalLoad[1] / 1000.0, 1);
        std::string loads2 = "RL " + fixed(frame.vehicle.normalLoad[2] / 1000.0, 1) + " RR " + fixed(frame.vehicle.normalLoad[3] / 1000.0, 1);
        line("LOAD KN", loads, white);
        line("", loads2, white);
        std::string susp = fixed(frame.vehicle.suspensionCompression[0] * 1000.0, 0) + " " + fixed(frame.vehicle.suspensionCompression[1] * 1000.0, 0)
            + " " + fixed(frame.vehicle.suspensionCompression[2] * 1000.0, 0) + " " + fixed(frame.vehicle.suspensionCompression[3] * 1000.0, 0) + " MM";
        line("SUSP", susp, white);
        const double frontDrive = frame.driveline.wheelTorque[0] + frame.driveline.wheelTorque[1];
        const double rearDrive = frame.driveline.wheelTorque[2] + frame.driveline.wheelTorque[3];
        line("DRIVE F/R", fixed(frontDrive, 0) + " / " + fixed(rearDrive, 0) + " NM", white);
        static const char* cameras[] = {"CHASE", "HOOD", "ORBIT", "ENGINE"};
        line("CAMERA", std::string(cameras[std::clamp(camera.mode, 0, 3)])
                 + ((camera.cutaway || camera.mode == 3) ? " CUTAWAY" : ""), white);
        // Controls guide.
        y = std::max(y, 560.0f);
        addRect(b, sx + 18, y, sidebar - 36, 1, rgba(0.20f, 0.28f, 0.34f, 1.0f));
        y += 12.0f;
        addText(b, sx + 18, y, 1.75f, "W/S THR/BRK  A/D STEER", muted); y += 19.0f;
        addText(b, sx + 18, y, 1.75f, "E/Q SHIFT  SPACE HANDBRAKE", muted); y += 19.0f;
        addText(b, sx + 18, y, 1.75f, "1-4 CAMERA  C CUTAWAY", muted); y += 19.0f;
        addText(b, sx + 18, y, 1.75f, "R RESET  ESC QUIT  WHEEL ZOOM", muted);
        // Bottom status.
        const float bottom = height - 76.0f;
        addText(b, sx + 18, bottom, 1.75f, "FPS " + fixed(frame.fps, 0) + "  PHYS " + fixed(frame.throughput, 2) + "X", muted);
        if (frame.audioLatencyMs >= 0)
            addText(b, sx + 18, bottom + 20.0f, 1.75f,
                    "AUDIO " + fixed(frame.audioLatencyMs, 0) + " MS  " + std::to_string(frame.audioUnderruns) + " STARVED", muted);
        else
            addText(b, sx + 18, bottom + 20.0f, 1.75f, "AUDIO DEVICE UNAVAILABLE", muted);
        addText(b, sx + 18, bottom + 40.0f, 1.75f, "OPENGL 3D  " + fixed(static_cast<double>(width_), 0) + "X" + fixed(static_cast<double>(height_), 0), muted);
        if (!frame.error.empty())
            addText(b, sx + 18, height - 110.0f, 1.75f, frame.error, amber);
    }

    HWND window_{};
    HDC dc_{};
    HGLRC context_{};
    std::unique_ptr<GL3> gl_;
    GLuint program_{}, skyProgram_{};
    GLint uModel_{}, uMVP_{}, uEye_{}, uLight_{}, uFogColor_{}, uFogDensity_{}, uAlpha_{}, uUnlit_{};
    GLint skyHorizon_{}, skyZenith_{};
    GLuint staticVao_{}, staticVbo_{}, dynamicVao_{}, dynamicVbo_{}, skyVao_{};
    GLuint bodyVao_{}, bodyVbo_{};
    GLsizei bodyCount_{};
    MeshInfo staticMesh_, bodyMesh_;
    int width_{1440}, height_{900};
    const V3 skyHorizonColor_{0.62f, 0.76f, 0.88f};
    const V3 skyZenithColor_{0.16f, 0.36f, 0.68f};
    std::unique_ptr<Track> track_;
    VehicleConfig config_;
    std::string driver_;
    std::array<double, 4> visualWheelAngle_{};
    bool cameraInitialized_{};
    V3 smoothedEye_{}, smoothedTarget_{};
    FrameState visualFrame_;
};

// ---------------------------------------------------------------------------
// Win32 application
// ---------------------------------------------------------------------------
class DriveApplication {
public:
    explicit DriveApplication(Options options) : options_(std::move(options)) {
        camera_.mode = options_.camera;
        camera_.cutaway = options_.cutaway || options_.camera == 3;
    }

    int run(HINSTANCE instance, int show) {
        windowClass_.cbSize = sizeof(windowClass_);
        windowClass_.hInstance = instance;
        windowClass_.lpfnWndProc = windowProc;
        windowClass_.lpszClassName = L"KinetraDrive3D";
        windowClass_.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        windowClass_.hbrBackground = nullptr;
        if (!RegisterClassExW(&windowClass_)) throw std::runtime_error("could not register drive window class");
        window_ = CreateWindowExW(0, windowClass_.lpszClassName, L"Kinetra Dynamics | 3D Drive",
                                  WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN, CW_USEDEFAULT, CW_USEDEFAULT,
                                  1460, 940, nullptr, nullptr, instance, this);
        if (!window_) throw std::runtime_error("could not create drive window");
        if (options_.config.empty()) {
            std::array<wchar_t, 32768> executable{};
            const auto count = GetModuleFileNameW(nullptr, executable.data(), static_cast<DWORD>(executable.size()));
            options_.config = defaultConfigPath(std::wstring_view(executable.data(), count));
        }
        if (options_.threads == 0) options_.threads = defaultWorkerCount();
        const TrackConfig trackConfig = defaultTrackConfig();
        track_ = std::make_unique<Track>(trackConfig);
        trackLength_ = track_->length();
        input_ = std::make_shared<SharedInput>();
        output_ = std::make_shared<SharedOutput>();
        audio_ = std::make_unique<AudioQueue>();
        worker_ = std::make_unique<Worker>(options_, *audio_, input_, output_);
        const auto primeDeadline = Clock::now() + std::chrono::milliseconds(1500);
        while (audio_->size() < idleRingFrames && Clock::now() < primeDeadline) {
            bool failed{};
            {
                std::lock_guard lock(output_->mutex);
                failed = !output_->error.empty();
            }
            if (failed) break;
            Sleep(2);
        }
        started_ = Clock::now();
        try { player_ = std::make_unique<WavePlayer>(*audio_, 0, 256); }
        catch (...) { player_.reset(); }
        ShowWindow(window_, options_.capture.empty() ? show : SW_SHOWNOACTIVATE);
        UpdateWindow(window_);
        layout();
        if (!renderer_) throw std::runtime_error(error_.empty() ? "OpenGL renderer unavailable" : error_);
        timeBeginPeriod(1);
        lastTick_ = Clock::now();
        auto nextFrame = lastTick_;
        int exitCode = 0;
        MSG message{};
        bool quit = false;
        while (!quit) {
            while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
                if (message.message == WM_QUIT) {
                    exitCode = static_cast<int>(message.wParam);
                    quit = true;
                    break;
                }
                TranslateMessage(&message);
                DispatchMessageW(&message);
            }
            if (quit || (finished_ && !IsWindow(window_))) break;
            if (!finished_) {
                tick();
                if (finished_ && !IsWindow(window_)) break;
            }
            nextFrame += std::chrono::microseconds(16667);
            const auto now = Clock::now();
            if (now - nextFrame > std::chrono::milliseconds(80)) nextFrame = now;
            if (now < nextFrame) std::this_thread::sleep_until(nextFrame);
        }
        timeEndPeriod(1);
        return exitCode;
    }

    LRESULT dispatch(HWND window, UINT message, WPARAM wp, LPARAM lp) {
        switch (message) {
        case WM_NCCREATE: {
            const auto* params = reinterpret_cast<CREATESTRUCT*>(lp);
            SetWindowLongPtrW(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(params->lpCreateParams));
            return TRUE;
        }
        case WM_SIZE:
            layout();
            return 0;
        case WM_GETMINMAXINFO: {
            auto* info = reinterpret_cast<MINMAXINFO*>(lp);
            info->ptMinTrackSize = {1100, 720};
            return 0;
        }
        case WM_ERASEBKGND: return 1;
        case WM_PAINT: {
            ValidateRect(window, nullptr);
            return 0;
        }
        case WM_TIMER:
            tick();
            return 0;
        case WM_KEYDOWN:
            keyDown(static_cast<int>(wp), !(lp & (1L << 30)));
            return 0;
        case WM_KEYUP:
            keyUp(static_cast<int>(wp));
            return 0;
        case WM_KILLFOCUS:
            for (auto& key : keys_) key = false;
            syncInput();
            return 0;
        case WM_LBUTTONDOWN:
            dragging_ = true;
            lastMouseX_ = static_cast<int>(GET_X_LPARAM(lp));
            lastMouseY_ = static_cast<int>(GET_Y_LPARAM(lp));
            SetCapture(window);
            return 0;
        case WM_LBUTTONUP:
            dragging_ = false;
            ReleaseCapture();
            return 0;
        case WM_MOUSEMOVE:
            if (dragging_) {
                const int x = static_cast<int>(GET_X_LPARAM(lp));
                const int y = static_cast<int>(GET_Y_LPARAM(lp));
                const float dx = static_cast<float>(x - lastMouseX_) * 0.008f;
                const float dy = static_cast<float>(y - lastMouseY_) * 0.008f;
                lastMouseX_ = x;
                lastMouseY_ = y;
                camera_.orbitYaw -= dx;
                camera_.orbitPitch = std::clamp(camera_.orbitPitch + dy, -0.15f, 1.35f);
            }
            return 0;
        case WM_MOUSEWHEEL:
            camera_.orbitDistance = std::clamp(camera_.orbitDistance * (GET_WHEEL_DELTA_WPARAM(wp) > 0 ? 0.88f : 1.14f), 3.0f, 22.0f);
            return 0;
        case WM_CLOSE:
            finish();
            return 0;
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
        default:
            return DefWindowProcW(window, message, wp, lp);
        }
    }

private:
    static LRESULT CALLBACK windowProc(HWND window, UINT message, WPARAM wp, LPARAM lp) {
        if (message == WM_NCCREATE) {
            const auto* params = reinterpret_cast<CREATESTRUCT*>(lp);
            SetWindowLongPtrW(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(params->lpCreateParams));
        }
        if (message == WM_NCCREATE) return TRUE;
        const auto app = reinterpret_cast<DriveApplication*>(GetWindowLongPtrW(window, GWLP_USERDATA));
        return app ? app->dispatch(window, message, wp, lp) : DefWindowProcW(window, message, wp, lp);
    }

    void layout() {
        if (!window_) return;
        RECT rect{};
        GetClientRect(window_, &rect);
        width_ = std::max(1, static_cast<int>(rect.right - rect.left));
        height_ = std::max(1, static_cast<int>(rect.bottom - rect.top));
        if (renderer_) renderer_->resize(width_, height_);
        if (!renderer_ && width_ > 2) {
            try {
                renderer_ = std::make_unique<Renderer>(window_, defaultTrackConfig());
                renderer_->resize(width_, height_);
            } catch (const std::exception& cause) {
                error_ = cause.what();
            }
        }
    }

    void keyDown(int key, bool first) {
        if (key < 0 || key >= static_cast<int>(keys_.size())) return;
        keys_[static_cast<std::size_t>(key)] = true;
        if (first) {
            std::lock_guard lock(input_->mutex);
            if (key == 'E' || key == VK_SHIFT || key == VK_LSHIFT || key == VK_RSHIFT) input_->shiftUp = true;
            if (key == 'Q' || key == VK_CONTROL || key == VK_LCONTROL || key == VK_RCONTROL) input_->shiftDown = true;
            if (key == 'R') input_->reset = true;
            if (key == 'C') camera_.cutaway = !camera_.cutaway;
            if (key == 'V') {
                camera_.mode = (camera_.mode + 1) % 4;
                if (camera_.mode == 3) camera_.cutaway = true;
            }
            if (key >= '1' && key <= '4') {
                camera_.mode = key - '1';
                if (camera_.mode == 3) camera_.cutaway = true;
            }
            if (key == VK_ESCAPE) PostMessageW(window_, WM_CLOSE, 0, 0);
        }
        syncInput();
    }
    void keyUp(int key) {
        if (key >= 0 && key < static_cast<int>(keys_.size())) keys_[static_cast<std::size_t>(key)] = false;
        syncInput();
    }
    bool keyPressed(std::initializer_list<int> codes) const {
        for (int code : codes)
            if (code >= 0 && code < static_cast<int>(keys_.size()) && keys_[static_cast<std::size_t>(code)]) return true;
        return false;
    }

    void pollGamepad() {
        gamepad_.throttle = gamepad_.brake = gamepad_.steer = gamepad_.handbrake = 0.0;
        if (!xinputLoaded_) {
            xinputLoaded_ = true;
            xinputModule_ = LoadLibraryW(L"xinput1_4.dll");
            if (!xinputModule_) xinputModule_ = LoadLibraryW(L"xinput1_3.dll");
            if (xinputModule_) {
                xinputGetState_ = reinterpret_cast<XInputGetStateFn>(GetProcAddress(xinputModule_, "XInputGetState"));
            }
        }
        if (!xinputGetState_) return;
        XInputState state{};
        if (xinputGetState_(0, &state) != 0) return;
        auto axis = [](short value) {
            const float v = static_cast<float>(value) / 32767.0f;
            return std::abs(v) < 0.12f ? 0.0f : std::clamp(v, -1.0f, 1.0f);
        };
        const float lx = axis(state.Gamepad.sThumbLX);
        const float ly = axis(state.Gamepad.sThumbLY);
        const float lt = static_cast<float>(state.Gamepad.bLeftTrigger) / 255.0f;
        const float rt = static_cast<float>(state.Gamepad.bRightTrigger) / 255.0f;
        gamepad_.steer = -lx; // XInput positive X is right; Kinetra steer is positive left.
        gamepad_.throttle = std::max(rt, std::max(0.0f, ly));
        gamepad_.brake = std::max(lt, std::max(0.0f, -ly));
        if (state.Gamepad.wButtons & 0x4000) gamepad_.handbrake = 1.0; // A
        const bool up = (state.Gamepad.wButtons & 0x2000) != 0; // X
        const bool down = (state.Gamepad.wButtons & 0x1000) != 0; // B
        if (up && !gamepadUp_) { std::lock_guard lock(input_->mutex); input_->shiftUp = true; }
        if (down && !gamepadDown_) { std::lock_guard lock(input_->mutex); input_->shiftDown = true; }
        if ((state.Gamepad.wButtons & 0x0008) && !gamepadReset_) { // Y
            std::lock_guard lock(input_->mutex);
            input_->reset = true;
        }
        gamepadUp_ = up;
        gamepadDown_ = down;
        gamepadReset_ = (state.Gamepad.wButtons & 0x0008) != 0;
    }

    void syncInput() {
        if (!input_) return;
        pollGamepad();
        const double keyThrottle = keyPressed({'W', VK_UP}) ? 1.0 : 0.0;
        const double keyBrake = keyPressed({'S', VK_DOWN}) ? 1.0 : 0.0;
        const double keySteer = (keyPressed({'A', VK_LEFT}) ? -1.0 : 0.0) + (keyPressed({'D', VK_RIGHT}) ? 1.0 : 0.0);
        const double keyHandbrake = keyPressed({VK_SPACE}) ? 1.0 : 0.0;
        std::lock_guard lock(input_->mutex);
        input_->throttle = std::max(keyThrottle, static_cast<double>(gamepad_.throttle));
        input_->brake = std::max(keyBrake, static_cast<double>(gamepad_.brake));
        input_->steer = std::clamp(keySteer + static_cast<double>(gamepad_.steer), -1.0, 1.0);
        input_->handbrake = std::max(keyHandbrake, static_cast<double>(gamepad_.handbrake));
    }

    void tick() {
        ++frameCounter_;
        const auto now = Clock::now();
        const double realDt = std::chrono::duration<double>(now - lastTick_).count();
        lastTick_ = now;
        fpsAvg_ = fpsAvg_ * 0.92 + (realDt > 1e-6 ? 1.0 / realDt : 0.0) * 0.08;
        syncInput();
        if (options_.seconds > 0 && !finished_) {
            const double elapsed = std::chrono::duration<double>(now - started_).count();
            if (elapsed >= options_.seconds) {
                finish();
                return;
            }
        }
        {
            std::lock_guard lock(output_->mutex);
            if (!output_->error.empty()) {
                error_.assign(output_->error.begin(), output_->error.end());
                if (!finished_) {
                    finished_ = true;
                    writeLog();
                    if (renderer_ && !options_.capture.empty()) {
                        renderFrame(0.016);
                        renderer_->capture(options_.capture);
                    }
                    PostQuitMessage(1);
                    return;
                }
            } else if (output_->ready) {
                frame_.telemetry = output_->telemetry;
                frame_.vehicle = output_->vehicle;
                frame_.projection = output_->projection;
                frame_.engine = output_->engine;
                frame_.driveline = output_->driveline;
                frame_.visual = output_->visual;
                frame_.gear = output_->gear;
                frame_.totalRatio = output_->totalRatio;
                frame_.throughput = output_->throughput;
                frame_.ready = true;
                frame_.surface = track_->surface(frame_.vehicle.x, frame_.vehicle.y);
            }
        }
        frame_.error = error_;
        frame_.fps = fpsAvg_;
        if (player_) {
            frame_.audioLatencyMs = player_->latencyMs();
            frame_.audioUnderruns = player_->underruns();
            frame_.audioDrains = player_->queueDrains();
        }
        renderFrame(realDt);
        if (renderer_) renderer_->swapBuffers();
    }

    void renderFrame(double dt) {
        if (!renderer_) return;
        renderer_->draw(frame_, camera_, dt);
    }

    void finish() {
        if (finished_) return;
        finished_ = true;
        if (renderer_ && !options_.capture.empty()) {
            renderFrame(0.016);
            renderer_->capture(options_.capture);
            renderer_->swapBuffers();
        }
        writeLog();
        worker_.reset();
        player_.reset();
        audio_.reset();
        renderer_.reset();
        DestroyWindow(window_);
    }

    void writeLog() {
        if (options_.log.empty()) return;
        std::ofstream out(options_.log);
        if (!out) return;
        out << std::setprecision(9)
            << "scenario=drive3d autopilot=" << (options_.autopilot ? 1 : 0)
            << "\nbackend=opengl\nthreads=" << options_.threads
            << "\nsimulated_s=" << frame_.telemetry.time
            << "\nspeed_kmh=" << frame_.telemetry.speedKmh
            << "\nrpm=" << frame_.telemetry.rpm
            << "\ngear=" << frame_.telemetry.gear
            << "\nclutch=" << frame_.telemetry.clutch
            << "\nthrottle=" << frame_.telemetry.throttle
            << "\nbrake=" << frame_.telemetry.brake
            << "\nsteer=" << frame_.telemetry.steer
            << "\ntrack_s=" << frame_.projection.s
            << "\nlateral_m=" << frame_.projection.lateral
            << "\noff_track=" << (frame_.telemetry.offTrack ? 1 : 0)
            << "\nlaps=" << frame_.telemetry.laps
            << "\nlap_time_s=" << frame_.telemetry.lapTime
            << "\nbest_lap_s=" << frame_.telemetry.bestLapTime
            << "\nlast_lap_s=" << frame_.telemetry.lastLapTime
            << "\nz_m=" << frame_.vehicle.z
            << "\nroll_deg=" << frame_.vehicle.roll / degrees
            << "\npitch_deg=" << frame_.vehicle.pitch / degrees
            << "\nload_fl_n=" << frame_.vehicle.normalLoad[0]
            << "\nload_fr_n=" << frame_.vehicle.normalLoad[1]
            << "\nload_rl_n=" << frame_.vehicle.normalLoad[2]
            << "\nload_rr_n=" << frame_.vehicle.normalLoad[3]
            << "\nsusp_fl_m=" << frame_.vehicle.suspensionCompression[0]
            << "\nsusp_fr_m=" << frame_.vehicle.suspensionCompression[1]
            << "\nsusp_rl_m=" << frame_.vehicle.suspensionCompression[2]
            << "\nsusp_rr_m=" << frame_.vehicle.suspensionCompression[3]
            << "\ndrive_front_nm=" << (frame_.driveline.wheelTorque[0] + frame_.driveline.wheelTorque[1])
            << "\ndrive_rear_nm=" << (frame_.driveline.wheelTorque[2] + frame_.driveline.wheelTorque[3])
            << "\nphysics_factor=" << frame_.throughput
            << "\nfps=" << fpsAvg_
            << "\ncamera=" << camera_.mode
            << "\ncutaway=" << (camera_.cutaway ? 1 : 0)
            << "\naudio_latency_ms=" << (player_ ? player_->latencyMs() : -1)
            << "\naudio_underrun_blocks=" << (player_ ? player_->underruns() : 0)
            << "\naudio_device_queue_drains=" << (player_ ? player_->queueDrains() : 0)
            << "\nframes=" << frameCounter_
            << "\nrenderer=" << (renderer_ ? renderer_->driver() : std::string("unavailable"))
            << "\nerror=" << error_ << '\n';
    }

    struct XInputState {
        std::uint32_t dwPacketNumber;
        struct {
            std::uint16_t wButtons;
            std::uint8_t bLeftTrigger, bRightTrigger;
            std::int16_t sThumbLX, sThumbLY, sThumbRX, sThumbRY;
        } Gamepad;
    };
    using XInputGetStateFn = std::uint32_t(__stdcall*)(std::uint32_t, XInputState*);

    Options options_;
    WNDCLASSEXW windowClass_{};
    HWND window_{};
    int width_{1450}, height_{910};
    TrackConfig trackConfig_;
    std::unique_ptr<Track> track_;
    double trackLength_{};
    std::shared_ptr<SharedInput> input_;
    std::shared_ptr<SharedOutput> output_;
    std::unique_ptr<AudioQueue> audio_;
    std::unique_ptr<WavePlayer> player_;
    std::unique_ptr<Worker> worker_;
    std::unique_ptr<Renderer> renderer_;
    FrameState frame_;
    CameraSettings camera_;
    std::array<bool, 256> keys_{};
    Clock::time_point started_{}, lastTick_{};
    double fpsAvg_{60.0};
    std::uint64_t frameCounter_{};
    bool finished_{};
    bool dragging_{};
    int lastMouseX_{}, lastMouseY_{};
    std::string error_;
    struct PadState { float throttle{}, brake{}, steer{}, handbrake{}; } gamepad_;
    bool gamepadUp_{}, gamepadDown_{}, gamepadReset_{}, xinputLoaded_{};
    HMODULE xinputModule_{};
    XInputGetStateFn xinputGetState_{};
};

} // namespace

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, LPWSTR, int show) {
    Options options;
    int argc{};
    LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (!argv) return 1;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::wstring option = argv[i];
            if (option == L"--autopilot") { options.autopilot = true; continue; }
            if (option == L"--cuda") { options.cuda = true; continue; }
            if (option == L"--cutaway") { options.cutaway = true; continue; }
            if (i + 1 >= argc) throw std::invalid_argument("missing command-line option value");
            if (option == L"--config") options.config = argv[++i];
            else if (option == L"--log") options.log = argv[++i];
            else if (option == L"--capture") options.capture = argv[++i];
            else if (option == L"--ir") options.ir = argv[++i];
            else if (option == L"--seconds") options.seconds = std::clamp(std::stod(argv[++i]), 0.5, 600.0);
            else if (option == L"--threads") {
                options.threads = static_cast<unsigned>(std::stoi(argv[++i]));
                if (options.threads < 1 || options.threads > 12) throw std::invalid_argument("expected 1 to 12 workers");
            } else if (option == L"--camera") {
                const std::wstring cam = argv[++i];
                if (cam == L"chase") options.camera = 0;
                else if (cam == L"cockpit") options.camera = 1;
                else if (cam == L"orbit") options.camera = 2;
                else if (cam == L"engine" || cam == L"cutaway") options.camera = 3;
                else throw std::invalid_argument("expected chase, cockpit, orbit or engine camera");
            } else if (option == L"--source") {
                const std::wstring source = argv[++i];
                if (source == L"runner") options.source = ExhaustSource::runner;
                else if (source == L"tailpipe") options.source = ExhaustSource::tailpipe;
                else throw std::invalid_argument("expected runner or tailpipe exhaust source");
            } else throw std::invalid_argument("unknown command-line option");
        }
        LocalFree(argv);
        argv = nullptr;
        SetProcessDPIAware();
        DriveApplication app(std::move(options));
        return app.run(instance, show);
    } catch (const std::exception& cause) {
        if (argv) LocalFree(argv);
        if (!options.log.empty()) { std::ofstream out(options.log); out << cause.what() << '\n'; }
        if (options.capture.empty()) MessageBoxA(nullptr, cause.what(), "Kinetra Drive", MB_ICONERROR | MB_OK);
        return 1;
    }
}
