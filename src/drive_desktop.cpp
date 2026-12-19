#include "kinetra/config.hpp"
#include "kinetra/drive_session.hpp"
#include "kinetra/dyno_curve.hpp"
#include "kinetra/gamepad_input.hpp"
#include "kinetra/gauge.hpp"
#include "kinetra/keyboard_input.hpp"
#include "kinetra/presets.hpp"
#include "kinetra/replay.hpp"
#include "kinetra/track_presets.hpp"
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
#include <bit>
#include <unordered_map>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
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
#ifndef GL_FRAMEBUFFER
#define GL_FRAMEBUFFER 0x8D40
#endif
#ifndef GL_READ_FRAMEBUFFER
#define GL_READ_FRAMEBUFFER 0x8CA8
#endif
#ifndef GL_DRAW_FRAMEBUFFER
#define GL_DRAW_FRAMEBUFFER 0x8CA9
#endif
#ifndef GL_RENDERBUFFER
#define GL_RENDERBUFFER 0x8D41
#endif
#ifndef GL_COLOR_ATTACHMENT0
#define GL_COLOR_ATTACHMENT0 0x8CE0
#endif
#ifndef GL_DEPTH_ATTACHMENT
#define GL_DEPTH_ATTACHMENT 0x8D00
#endif
#ifndef GL_FRAMEBUFFER_COMPLETE
#define GL_FRAMEBUFFER_COMPLETE 0x8CD5
#endif
#ifndef GL_RGBA8
#define GL_RGBA8 0x8058
#endif
#ifndef GL_DEPTH_COMPONENT24
#define GL_DEPTH_COMPONENT24 0x81A6
#endif
#ifndef GL_DEPTH_COMPONENT
#define GL_DEPTH_COMPONENT 0x1902
#endif
#ifndef GL_TEXTURE0
#define GL_TEXTURE0 0x84C0
#endif
#ifndef GL_TEXTURE1
#define GL_TEXTURE1 0x84C1
#endif
#ifndef GL_TEXTURE2
#define GL_TEXTURE2 0x84C2
#endif
#ifndef GL_TEXTURE3
#define GL_TEXTURE3 0x84C3
#endif
#ifndef GL_NONE
#define GL_NONE 0
#endif
#ifndef GL_LINEAR
#define GL_LINEAR 0x2601
#endif
#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif
#ifndef GL_TEXTURE_MIN_FILTER
#define GL_TEXTURE_MIN_FILTER 0x2801
#endif
#ifndef GL_TEXTURE_MAG_FILTER
#define GL_TEXTURE_MAG_FILTER 0x2800
#endif
#ifndef GL_TEXTURE_WRAP_S
#define GL_TEXTURE_WRAP_S 0x2802
#endif
#ifndef GL_TEXTURE_WRAP_T
#define GL_TEXTURE_WRAP_T 0x2803
#endif
#ifndef GL_RGBA
#define GL_RGBA 0x1908
#endif
#ifndef GL_UNSIGNED_BYTE
#define GL_UNSIGNED_BYTE 0x1401
#endif
#ifndef GL_FLOAT
#define GL_FLOAT 0x1406
#endif
#ifndef GL_COLOR_BUFFER_BIT
#define GL_COLOR_BUFFER_BIT 0x00004000
#endif
#ifndef GL_DEPTH_BUFFER_BIT
#define GL_DEPTH_BUFFER_BIT 0x00000100
#endif
#ifndef GL_TEXTURE_2D
#define GL_TEXTURE_2D 0x0DE1
#endif
#ifndef GL_RGB
#define GL_RGB 0x1907
#endif
#ifndef GL_RGBA16F
#define GL_RGBA16F 0x881A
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

// Exact closest distance between two nondegenerate line segments, used only
// when constructing the cached header meshes.
float segmentDistance(V3 a0,V3 a1,V3 b0,V3 b1) {
    const auto pointDistance=[](V3 point,V3 start,V3 end) {
        const V3 d=end-start;
        const float q=dot(d,d);
        const float t=q>0?std::clamp(dot(point-start,d)/q,0.f,1.f):0.f;
        return length(point-(start+d*t));
    };
    float nearest=std::min({pointDistance(a0,b0,b1),pointDistance(a1,b0,b1),
                           pointDistance(b0,a0,a1),pointDistance(b1,a0,a1)});
    const V3 u=a1-a0,v=b1-b0,w=a0-b0;
    const double uu=dot(u,u),uv=dot(u,v),vv=dot(v,v),uw=dot(u,w),vw=dot(v,w);
    const double determinant=uu*vv-uv*uv;
    if(determinant>1e-10*uu*vv) {
        const double s=(uv*vw-vv*uw)/determinant,t=(uu*vw-uv*uw)/determinant;
        if(s>=0 && s<=1 && t>=0 && t<=1)
            nearest=std::min(nearest,length(w+u*static_cast<float>(s)-v*static_cast<float>(t)));
    }
    return nearest;
}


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
    static M4 ortho3D(float left, float right, float bottom, float top, float nearPlane, float farPlane) {
        M4 r = identity();
        r.m[0] = 2.0f / (right - left);
        r.m[5] = 2.0f / (top - bottom);
        r.m[10] = -2.0f / (farPlane - nearPlane);
        r.m[12] = -(right + left) / (right - left);
        r.m[13] = -(top + bottom) / (top - bottom);
        r.m[14] = -(farPlane + nearPlane) / (farPlane - nearPlane);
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
template <typename T> T glProcOptional(const char* name) {
    PROC function = wglGetProcAddress(name);
    auto address = reinterpret_cast<std::uintptr_t>(function);
    if (address <= 3 || address == static_cast<std::uintptr_t>(-1)) {
        const HMODULE module = GetModuleHandleW(L"opengl32.dll");
        function = module ? GetProcAddress(module, name) : nullptr;
        address = reinterpret_cast<std::uintptr_t>(function);
    }
    if (address <= 3 || address == static_cast<std::uintptr_t>(-1)) return nullptr;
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
    KIN_GL(void, Uniform2f, (GLint, float, float));
    KIN_GL(void, Uniform1f, (GLint, float));
    KIN_GL(void, Uniform1i, (GLint, int));
    KIN_GL(void, ActiveTexture, (GLenum));
    KIN_GL(void, GenFramebuffers, (GLsizei, GLuint*));
    KIN_GL(void, BindFramebuffer, (GLenum, GLuint));
    KIN_GL(void, DeleteFramebuffers, (GLsizei, const GLuint*));
    KIN_GL(void, FramebufferTexture2D, (GLenum, GLenum, GLenum, GLuint, GLint));
    KIN_GL(GLenum, CheckFramebufferStatus, (GLenum));
    KIN_GL(void, GenRenderbuffers, (GLsizei, GLuint*));
    KIN_GL(void, BindRenderbuffer, (GLenum, GLuint));
    KIN_GL(void, DeleteRenderbuffers, (GLsizei, const GLuint*));
    KIN_GL(void, RenderbufferStorage, (GLenum, GLenum, GLsizei, GLsizei));
    KIN_GL(void, FramebufferRenderbuffer, (GLenum, GLenum, GLenum, GLuint));
    KIN_GL(void, BlitFramebuffer, (GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLbitfield, GLenum));
};
#undef KIN_GL

#include "drive_graphics_post.hpp"

const char* sceneVertexShader = R"GLSL(#version 330 core
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNormal;
layout(location=2) in vec4 aColor;
layout(location=3) in vec2 aUv;
layout(location=4) in vec2 aMaterial;
uniform mat4 uModel;
uniform mat4 uMVP;
uniform mat4 uLightVP;
uniform vec3 uContactNormal;
uniform float uContactOffset;
out vec3 vWorld;
out vec3 vNormal;
out vec4 vColor;
out vec2 vUv;
out float vRough;
out float vMetal;
out vec4 vLightPos;
void main() {
    float penetration = min(0.0, dot(uContactNormal,aPos)+uContactOffset);
    vec3 position = aPos-uContactNormal*penetration/max(dot(uContactNormal,uContactNormal),0.000001);
    vec4 world = uModel * vec4(position, 1.0);
    vWorld = world.xyz;
    vNormal = transpose(inverse(mat3(uModel))) * (penetration<0.0 ? -uContactNormal : aNormal);
    vColor = aColor;
    vUv = aUv;
    vRough = aMaterial.x;
    vMetal = aMaterial.y;
    vLightPos = uLightVP * world;
    gl_Position = uMVP * vec4(position, 1.0);
}
)GLSL";

const char* sceneFragmentShader = R"GLSL(#version 330 core
in vec3 vWorld;
in vec3 vNormal;
in vec4 vColor;
in vec2 vUv;
in float vRough;
in float vMetal;
in vec4 vLightPos;
uniform vec3 uEye;
uniform vec3 uLightDir;
uniform vec3 uFogColor;
uniform vec3 uSkyZenith;
uniform float uFogDensity;
uniform float uAlpha;
uniform int uUnlit;
uniform int uTextMode;
uniform int uUseShadow;
uniform int uUseFarShadow;
uniform int uDirectOutput;
uniform int uNearPcfRadius;
uniform int uFarPcfRadius;
uniform float uShadowTexel;
uniform float uShadowFarTexel;
uniform float uFarNormalOffset;
uniform float uFarBias;
uniform float uFarSlopeBias;
uniform mat4 uLightVPFar;
uniform sampler2D uShadowMap;
uniform sampler2D uShadowMapFar;
uniform sampler2D uFont;
out vec4 frag;
const float PI = 3.14159265359;

float hash13(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.yzx + 33.33);
    return fract((p.x + p.y) * p.z);
}
float vnoise(vec3 p) {
    vec3 i = floor(p), f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = mix(mix(hash13(i + vec3(0, 0, 0)), hash13(i + vec3(1, 0, 0)), f.x),
                  mix(hash13(i + vec3(0, 1, 0)), hash13(i + vec3(1, 1, 0)), f.x), f.y);
    float b = mix(mix(hash13(i + vec3(0, 0, 1)), hash13(i + vec3(1, 0, 1)), f.x),
                  mix(hash13(i + vec3(0, 1, 1)), hash13(i + vec3(1, 1, 1)), f.x), f.y);
    return mix(a, b, f.z);
}
float sampleNearShadow(vec3 p, float bias) {
    float sum = 0.0;
    float count = 0.0;
    for (int x = -2; x <= 2; ++x)
        for (int y = -2; y <= 2; ++y) {
            if (abs(x) > uNearPcfRadius || abs(y) > uNearPcfRadius) continue;
            float depth = texture(uShadowMap, p.xy + vec2(float(x), float(y)) * uShadowTexel).r;
            sum += (p.z - bias <= depth) ? 1.0 : 0.0;
            count += 1.0;
        }
    return sum / max(count, 1.0);
}
float sampleFarShadow(vec3 p, float bias) {
    float sum = 0.0;
    float count = 0.0;
    for (int x = -2; x <= 2; ++x)
        for (int y = -2; y <= 2; ++y) {
            if (abs(x) > uFarPcfRadius || abs(y) > uFarPcfRadius) continue;
            float depth = texture(uShadowMapFar, p.xy + vec2(float(x), float(y)) * uShadowFarTexel).r;
            sum += (p.z - bias <= depth) ? 1.0 : 0.0;
            count += 1.0;
        }
    return sum / max(count, 1.0);
}
float shadowVisibility(vec3 n) {
    if (uUseShadow == 0) return 1.0;
    float ndl = max(dot(normalize(uLightDir), n), 0.0);
    float nearVis = 1.0;
    float nearWeight = 0.0;
    if (vLightPos.w > 0.0) {
        vec3 p = vLightPos.xyz / vLightPos.w * 0.5 + 0.5;
        if (p.x > 0.0 && p.x < 1.0 && p.y > 0.0 && p.y < 1.0 && p.z >= 0.0 && p.z <= 1.0) {
            vec2 edge = min(p.xy, vec2(1.0) - p.xy);
            nearWeight = (uUseFarShadow != 0) ? smoothstep(0.0, 0.16, min(edge.x, edge.y)) : 1.0;
            if (nearWeight > 0.001) {
                float bias = max(0.00028, 0.00105 * (1.0 - ndl));
                nearVis = sampleNearShadow(p, bias);
            }
        }
    }
    if (uUseFarShadow != 0) {
        float farVis = 1.0;
        vec4 lp = uLightVPFar * vec4(vWorld + n * uFarNormalOffset, 1.0);
        if (lp.w > 0.0) {
            vec3 fp = lp.xyz / lp.w * 0.5 + 0.5;
            if (fp.x > 0.0 && fp.x < 1.0 && fp.y > 0.0 && fp.y < 1.0 && fp.z >= 0.0 && fp.z <= 1.0) {
                float bias = max(uFarBias, uFarSlopeBias * (1.0 - ndl));
                farVis = sampleFarShadow(fp, bias);
            }
        }
        return mix(farVis, nearVis, nearWeight);
    }
    return (nearWeight > 0.999) ? nearVis : 1.0;
}
vec3 environment(vec3 r, float rough) {
    // Partly desaturated sky dome for reflections keeps metal and paint from
    // taking on an excessive blue cast while preserving cool sky highlights.
    vec3 baseSky = mix(uFogColor, vec3(dot(uFogColor, vec3(0.333)) * 1.08), 0.35);
    vec3 horizonEnv = baseSky * 0.95 + vec3(0.050, 0.046, 0.040);
    vec3 zenithEnv = mix(uSkyZenith * 2.2, vec3(0.19, 0.27, 0.40), 0.55);
    float up = smoothstep(-0.12, 0.85, r.z);
    vec3 sky = mix(horizonEnv, zenithEnv, up);
    sky += horizonEnv * exp(-abs(r.z) * 5.0) * 0.22;
    vec3 groundEnv = vec3(0.085, 0.080, 0.068) + baseSky * 0.10;
    sky = mix(groundEnv, sky, smoothstep(-0.22, 0.02, r.z));
    float sd = max(dot(r, normalize(uLightDir)), 0.0);
    float specPow = mix(700.0, 10.0, rough * rough);
    sky += vec3(1.35, 1.18, 0.92) * pow(sd, specPow) * mix(4.5, 0.5, rough);
    return sky;
}
vec3 irradiance(vec3 n) {
    vec3 baseSky = mix(uFogColor, vec3(dot(uFogColor, vec3(0.333)) * 1.12), 0.40);
    vec3 sky = mix(baseSky + vec3(0.06, 0.055, 0.045), mix(uSkyZenith * 2.4, vec3(0.27, 0.35, 0.48), 0.50),
                   smoothstep(0.0, 0.9, n.z));
    vec3 ground = vec3(0.115, 0.105, 0.088) + uFogColor * 0.05;
    return mix(ground, sky, smoothstep(-0.25, 0.5, n.z));
}
vec3 directLight(vec3 n, vec3 v, vec3 l, vec3 diffuse, vec3 f0, vec3 radiance, float rough) {
    float nl = max(dot(n, l), 0.0);
    if (nl <= 0.0) return vec3(0.0);
    vec3 h = normalize(v + l);
    float nv = max(dot(n, v), 0.001);
    float nh = max(dot(n, h), 0.0);
    float hv = max(dot(h, v), 0.0);
    float a = max(rough * rough, 0.003);
    float a2 = a * a;
    float d = a2 / (PI * pow(nh * nh * (a2 - 1.0) + 1.0, 2.0));
    float k = (rough + 1.0) * (rough + 1.0) / 8.0;
    float gn = nv / (nv * (1.0 - k) + k), gl = nl / (nl * (1.0 - k) + k);
    vec3 f = f0 + (vec3(1.0) - f0) * pow(1.0 - hv, 5.0);
    return ((vec3(1.0) - f) * diffuse / PI + d * gn * gl * f / max(4.0 * nv * nl, 0.002)) * radiance * nl;
}
vec3 film(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}
vec3 srgb(vec3 x) { return mix(12.92 * x, 1.055 * pow(max(x, vec3(0.0)), vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), x)); }
void main() {
    if (uTextMode != 0) {
        float coverage = texture(uFont, vUv).r;
        frag = vec4(vColor.rgb, vColor.a * uAlpha * coverage);
        return;
    }
    if (uUnlit != 0) {
        frag = vec4(vColor.rgb, vColor.a * uAlpha);
        return;
    }
    vec3 n = normalize(vNormal);
    if (!gl_FrontFacing) n = -n;
    vec3 v = normalize(uEye - vWorld);
    vec3 l = normalize(uLightDir);
    vec3 base = vColor.rgb;
    float metal = clamp(vMetal, 0.0, 1.0);
    float rough = clamp(vRough, 0.045, 1.0);
    float clearcoat = clamp(vUv.x, 0.0, 1.0);
    float emissive = max(vUv.y, 0.0);

    // Deterministic world-space procedural surface detail: aggregate, grain and wear.
    float detailFade = 1.0 - clamp(length(fwidth(vWorld)) * 2.2, 0.0, 1.0);
    float coarse = vnoise(vWorld * 6.5 + n * 2.0);
    float fine = vnoise(vWorld * 21.0);
    float detail = mix(0.5, mix(coarse, fine, 0.35), detailFade);
    float aggregate = mix(0.5, fine, detailFade);
    if (metal < 0.5) {
        float macroFade = 1.0 - clamp(length(fwidth(vWorld)) * 0.20, 0.0, 1.0);
        float macro = mix(0.5, vnoise(vWorld * 0.65), macroFade);
        base *= 0.90 + 0.20 * detail;
        base *= 0.93 + 0.14 * macro;
        rough = clamp(rough + (aggregate - 0.5) * 0.14, 0.045, 1.0);
    } else {
        base *= 0.965 + 0.07 * detail;
        rough = clamp(rough + (detail - 0.5) * 0.08, 0.045, 1.0);
    }

    vec3 f0 = mix(vec3(0.04), base, metal);
    vec3 diffuse = base * (1.0 - metal);
    float nv = max(dot(n, v), 0.001);
    vec3 illuminated = diffuse * irradiance(n) * 0.46;
    vec3 r = reflect(-v, n);
    vec3 envF = f0 + (max(vec3(1.0 - rough), f0) - f0) * pow(clamp(1.0 - nv, 0.0, 1.0), 5.0);
    float specOcc = mix(1.0, clamp(nv + 0.25, 0.0, 1.0), rough);
    illuminated += environment(r, rough) * envF * mix(0.85, 0.35, rough) * specOcc;

    float visibility = shadowVisibility(n);
    illuminated += directLight(n, v, l, diffuse, f0, vec3(5.4, 5.0, 4.4), rough) * visibility;
    // Cool fill light from the opposite side to keep dark mechanical parts readable.
    illuminated += directLight(n, v, normalize(vec3(-0.55, 0.65, 0.35)), diffuse, f0, vec3(0.72, 0.86, 1.0), rough) * 0.38;
    if (clearcoat > 0.01) {
        vec3 ccF0 = vec3(0.04);
        illuminated += directLight(n, v, l, vec3(0.0), ccF0, vec3(5.4, 5.0, 4.4), 0.06) * visibility * clearcoat;
        illuminated += environment(r, 0.06) * (ccF0 + (vec3(1.0) - ccF0) * pow(1.0 - nv, 5.0)) * clearcoat * 0.8;
    }
    illuminated += base * emissive * 3.2;
    float fog = clamp(1.0 - exp(-length(uEye - vWorld) * uFogDensity), 0.0, 0.88);
    illuminated = mix(illuminated, uFogColor, fog);
    if (uDirectOutput != 0) illuminated = srgb(film(illuminated * 0.82));
    frag = vec4(illuminated, vColor.a * uAlpha);
}
)GLSL";

const char* depthVertexShader = R"GLSL(#version 330 core
layout(location=0) in vec3 aPos;
uniform mat4 uMVP;
uniform vec3 uContactNormal;
uniform float uContactOffset;
void main() {
    vec3 position = aPos-uContactNormal*min(0.0,dot(uContactNormal,aPos)+uContactOffset)
        /max(dot(uContactNormal,uContactNormal),0.000001);
    gl_Position=uMVP*vec4(position,1.0);
}
)GLSL";

const char* depthFragmentShader = R"GLSL(#version 330 core
void main() {}
)GLSL";

const char* skyVertexShader = R"GLSL(#version 330 core
out vec2 vNdc;
void main() {
    vec2 p = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);
    vNdc = p;
    gl_Position = vec4(p, 1.0, 1.0);
}
)GLSL";

const char* skyFragmentShader = R"GLSL(#version 330 core
in vec2 vNdc;
uniform vec3 uHorizon;
uniform vec3 uZenith;
uniform vec3 uLightDir;
uniform vec3 uCamForward;
uniform vec3 uCamRight;
uniform vec3 uCamUp;
uniform vec2 uProjScale;
uniform vec2 uProjShift;
uniform int uDirect;
out vec4 frag;
float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}
float noise2(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = hash21(i), b = hash21(i + vec2(1.0, 0.0)), c = hash21(i + vec2(0.0, 1.0)), d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}
float fbm(vec2 p) {
    float value = 0.0, amp = 0.5;
    for (int i = 0; i < 4; ++i) {
        value += amp * noise2(p);
        p = p * 2.03 + vec2(17.1, 9.2);
        amp *= 0.5;
    }
    return value;
}
vec3 film(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}
vec3 srgb(vec3 x) {
    return mix(12.92 * x, 1.055 * pow(max(x, vec3(0.0)), vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), x));
}
void main() {
    vec2 ndc = vNdc;
    vec3 dir = normalize(uCamForward + uCamRight * (-(ndc.x + uProjShift.x) * uProjScale.x)
                                         + uCamUp * (-(ndc.y + uProjShift.y) * uProjScale.y));
    float h = clamp(dir.z, -1.0, 1.0);
    float up = pow(clamp(h, 0.0, 1.0), 0.42);
    vec3 col = mix(uHorizon, uZenith, smoothstep(0.0, 0.9, up));
    col = mix(col, uHorizon * 1.08, exp(-abs(h) * 7.0) * 0.22);
    vec3 l = normalize(uLightDir);
    float sd = max(dot(dir, l), 0.0);
    vec3 sunColor = vec3(1.0, 0.86, 0.66);
    col += sunColor * (pow(sd, 1200.0) * 18.0 + pow(sd, 90.0) * 0.9 + pow(sd, 8.0) * 0.16);
    if (h > 0.02) {
        vec2 cuv = dir.xy / max(h + 0.12, 0.08);
        float clouds = fbm(cuv * 1.35 + vec2(3.1, 1.7));
        float wisp = smoothstep(0.62, 0.85, clouds) * smoothstep(0.02, 0.22, h);
        vec3 cloudCol = mix(uHorizon * 1.05, vec3(1.02, 1.00, 0.96), 0.65);
        col = mix(col, cloudCol, wisp * 0.26);
    }
    col = mix(col, uHorizon * 0.55, smoothstep(0.0, -0.18, h));
    if (uDirect != 0) col = srgb(film(col * 0.82));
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
    float uv[2];
    float rough;
    float metal;
};

struct Color {
    float r{}, g{}, b{}, a{1.0f};
    float rough{0.72f}, metal{0.0f};
    float clearcoat{0.0f}; // extra sharp specular coat (paint / polished trim)
    float emissive{0.0f};  // HDR self-illumination (lamps, hot parts)
};

Color rgba(float r, float g, float b, float a = 1.0f) { return {r, g, b, a, 0.72f, 0.0f}; }
Color material(float r, float g, float b, float rough, float metal, float a = 1.0f,
               float clearcoat = 0.0f, float emissive = 0.0f) {
    return {r, g, b, a, rough, metal, clearcoat, emissive};
}
Color withAlpha(Color color, float alpha) { color.a = alpha; return color; }

struct Builder {
    std::vector<Vtx> vertices;
    std::vector<Vtx> textVertices;
    M4 model = M4::identity();
    bool identityModel = true;

    void clear() {
        vertices.clear();
        textVertices.clear();
        model = M4::identity();
        identityModel = true;
    }
    void setModel(const M4& m) {
        model = m;
        identityModel = std::abs(m.m[12]) + std::abs(m.m[13]) + std::abs(m.m[14]) < 1e-9f
            && std::abs(m.m[0] - 1.0f) < 1e-6f && std::abs(m.m[5] - 1.0f) < 1e-6f && std::abs(m.m[10] - 1.0f) < 1e-6f
            && std::abs(m.m[1]) + std::abs(m.m[2]) + std::abs(m.m[4]) + std::abs(m.m[6])
             + std::abs(m.m[8]) + std::abs(m.m[9]) < 1e-6f;
    }
    Vtx makeVertex(V3 p, V3 n, Color c) const {
        if (identityModel)
            return {{p.x, p.y, p.z}, {n.x, n.y, n.z}, {c.r, c.g, c.b, c.a}, {c.clearcoat, c.emissive}, c.rough, c.metal};
        const V3 tp = transformPoint(model, p);
        const V3 tn = transformVector(model, n);
        return {{tp.x, tp.y, tp.z}, {tn.x, tn.y, tn.z}, {c.r, c.g, c.b, c.a}, {c.clearcoat, c.emissive}, c.rough, c.metal};
    }
    void vertex(V3 p, V3 n, Color c) { vertices.push_back(makeVertex(p, n, c)); }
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
        face(3, 2, 1, 0);
        face(5, 6, 7, 4);
        face(1, 5, 4, 0);
        face(2, 6, 5, 1);
        face(3, 7, 6, 2);
        face(0, 4, 7, 3);
        model = saved;
        identityModel = savedIdentity;
    }
    // Chamfered rectangular extrusion with closed ends and outward face normals.
    void beam(V3 a, V3 b, float width, float height, float bevel, Color color) {
        const V3 axis = unit(b - a);
        const V3 lateral = unit(cross(std::abs(axis.z) > 0.92f ? V3{0, 1, 0} : V3{0, 0, 1}, axis));
        const V3 vertical = cross(axis, lateral);
        const float w = width * 0.5f, h = height * 0.5f;
        const float c = std::min({bevel, w * 0.4f, h * 0.4f});
        const std::array<std::pair<float,float>,8> profile{{
            {-w+c,-h},{w-c,-h},{w,-h+c},{w,h-c},
            {w-c,h},{-w+c,h},{-w,h-c},{-w,-h+c}}};
        const auto point = [&](V3 origin, std::size_t i) {
            return origin + lateral * profile[i].first + vertical * profile[i].second;
        };
        for (std::size_t i=0; i<profile.size(); ++i) {
            const std::size_t j=(i+1)%profile.size();
            quad(point(a,i),point(a,j),point(b,j),point(b,i),color);
            tri(a,point(a,j),point(a,i),color);
            tri(b,point(b,i),point(b,j),color);
        }
    }

    // Swept round tubing. Parallel-transport the section along a cubic route
    // so the bends share continuous normals instead of overlapping spheres.
    void smoothTube(const std::vector<V3>& points, float radius, Color color, int sides=14) {
        if (points.size()<2) return;
        std::vector<V3> curve;
        for (std::size_t i=0; i+1<points.size(); ++i) {
            const V3 a=points[i?i-1:i], b=points[i], c=points[i+1],
                     d=points[std::min(i+2,points.size()-1)];
            for (int j=0; j<8; ++j) {
                const float t=j/8.0f, t2=t*t, t3=t2*t;
                curve.push_back((b*2+(c-a)*t+(a*2-b*5+c*4-d)*t2+
                                 (-a+b*3-c*3+d)*t3)*0.5f);
            }
        }
        curve.push_back(points.back());
        sweepTube(curve,radius,color,sides);
    }

    // Sweep along an already-sampled centreline, preserving the exact route.
    void sweepTube(const std::vector<V3>& curve,float radius,Color color,int sides=20) {
        if(curve.size()<2) return;
        std::vector<V3> radial;
        V3 side{};
        for (std::size_t i=0; i<curve.size(); ++i) {
            const V3 tangent=unit(curve[std::min(i+1,curve.size()-1)]-curve[i?i-1:i]);
            side=i?unit(side-tangent*dot(side,tangent)):
                unit(cross(tangent,std::abs(tangent.z)>0.9f?V3{1,0,0}:V3{0,0,1}));
            const V3 binormal=cross(tangent,side);
            for (int j=0; j<sides; ++j) {
                const float a=6.283185307f*j/sides;
                radial.push_back(side*std::cos(a)+binormal*std::sin(a));
            }
        }
        for (std::size_t i=0; i+1<curve.size(); ++i) for (int j=0; j<sides; ++j) {
            const int k=(j+1)%sides;
            const auto v=[&](std::size_t r,int q) {
                const V3 n=radial[r*sides+q]; vertex(curve[r]+n*radius,n,color);
            };
            v(i,j); v(i,k); v(i+1,k); v(i,j); v(i+1,k); v(i+1,j);
        }
    }
    // A broad common inlet accepts distinct primaries. Its stadium section
    // transitions continuously to a circular tail tube along the X axis.
    void headerCollector(V3 inlet,int primaryCount,float lanePitch,float primaryRadius,
                         float inletRadius,float length,float tailRadius,Color color) {
        constexpr int sides=48, rings=12;
        const float halfSpread=0.5f*lanePitch*(primaryCount-1);
        const auto section=[&](int ring,int j) {
            const float t=static_cast<float>(ring)/rings;
            const float blend=t*t*(3.f-2.f*t);
            const float theta=2.f*static_cast<float>(pi)*j/sides;
            const float c=std::cos(theta), v=std::sin(theta);
            const float radius=std::lerp(inletRadius,tailRadius,blend);
            // Half-circles are joined by straight top and bottom spans.
            const float spread=halfSpread*(1.f-blend);
            const float y=(c>=0?spread:-spread)+radius*c;
            return inlet+V3{-t*length,y,radius*v};
        };
        for(int ring=0;ring<rings;++ring) for(int j=0;j<sides;++j) {
            const V3 a=section(ring,j),b=section(ring+1,j);
            const V3 c=section(ring+1,j+1),d=section(ring,j+1);
            quad(a,b,c,d,color);
        }
        // A perforated flange closes only the area between the primaries.
        // Leave the actual circular bores open into the common chamber.
        const float edge=halfSpread+inletRadius;
        const auto bounds=[&](float y) {
            const float outerLead=std::max(0.f,std::abs(y)-halfSpread);
            const float outer=std::sqrt(std::max(0.f,inletRadius*inletRadius-outerLead*outerLead));
            float inner=0;
            for(int i=0;i<primaryCount;++i) {
                const float d=y-(-halfSpread+i*lanePitch);
                inner=std::max(inner,std::sqrt(std::max(0.f,primaryRadius*primaryRadius-d*d)));
            }
            return std::pair{inner,outer};
        };
        std::vector<float> stations;
        for(int i=0;i<=192;++i) stations.push_back(std::lerp(-edge,edge,i/192.f));
        for(int i=0;i<primaryCount;++i)
            for(float sign:{-1.f,1.f})
                stations.push_back(-halfSpread+i*lanePitch+sign*primaryRadius);
        std::sort(stations.begin(),stations.end());
        for(std::size_t i=1;i<stations.size();++i) {
            const float y0=stations[i-1],y1=stations[i];
            if(y1-y0<1e-7f) continue;
            const auto [low0,high0]=bounds(y0);
            const auto [low1,high1]=bounds(y1);
            quad(inlet+V3{0,y0,low0},inlet+V3{0,y1,low1},
                 inlet+V3{0,y1,high1},inlet+V3{0,y0,high0},color);
            quad(inlet+V3{0,y0,-high0},inlet+V3{0,y1,-high1},
                 inlet+V3{0,y1,-low1},inlet+V3{0,y0,-low0},color);
        }
    }

    void cylinder(V3 a, V3 b, float r0, float r1, int segments, Color color, bool caps = true) {
        const V3 axis = b - a;
        const float len = length(axis);
        if (len < 1e-8f) return;
        const V3 w = axis * (1.0f / len);
        const V3 u = unit(cross(w, std::abs(w.z) > 0.9f ? V3{1, 0, 0} : V3{0, 0, 1}));
        const V3 v = cross(w, u);
        const float slope = (r0 - r1) / len;
        const float step = 6.28318530718f / static_cast<float>(segments);
        for (int i = 0; i < segments; ++i) {
            const float t0 = step * static_cast<float>(i), t1 = t0 + step;
            const V3 r0a = u * std::cos(t0) + v * std::sin(t0);
            const V3 r0b = u * std::cos(t1) + v * std::sin(t1);
            const V3 n0 = unit(r0a + w * slope), n1 = unit(r0b + w * slope);
            const V3 a0 = a + r0a * r0, a1 = a + r0b * r0;
            const V3 b0 = b + r0a * r1, b1 = b + r0b * r1;
            vertex(a0, n0, color); vertex(a1, n1, color); vertex(b1, n1, color);
            vertex(a0, n0, color); vertex(b1, n1, color); vertex(b0, n0, color);
        }
        if (caps) {
            const V3 up = w, down = -w;
            for (int i = 0; i < segments; ++i) {
                const float t0 = step * static_cast<float>(i), t1 = t0 + step;
                const V3 r0a = u * std::cos(t0) + v * std::sin(t0);
                const V3 r0b = u * std::cos(t1) + v * std::sin(t1);
                if (r0 > 1e-6f) {
                    vertex(a, down, color);
                    vertex(a + r0b * r0, down, color);
                    vertex(a + r0a * r0, down, color);
                }
                if (r1 > 1e-6f) {
                    vertex(b, up, color);
                    vertex(b + r0a * r1, up, color);
                    vertex(b + r0b * r1, up, color);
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
            cylinder(pointAt(i), pointAt(i + 1), thickness, thickness, 6, color, false);
    }
    void tube(const std::vector<V3>& points, float radius, Color color, int segments = 10, bool joints = true) {
        for (std::size_t i = 0; i + 1 < points.size(); ++i)
            cylinder(points[i], points[i + 1], radius, radius, segments, color, i == 0);
        if (joints) {
            for (std::size_t i = 1; i + 1 < points.size(); ++i)
                sphere(points[i], radius * 1.02f, color, segments, 6);
        }
    }
    // Revolve a (radius, axialY) profile around local Y. Used for rounded
    // tires, rims, brake discs, pulleys, mufflers and differential housings.
    void revolveY(const std::vector<std::pair<float, float>>& profile, int segments, Color color) {
        if (profile.size() < 2) return;
        for (std::size_t j = 0; j + 1 < profile.size(); ++j) {
            const float r0 = profile[j].first, y0 = profile[j].second;
            const float r1 = profile[j + 1].first, y1 = profile[j + 1].second;
            const float dr = r1 - r0, dy = y1 - y0;
            const float len = std::sqrt(dr * dr + dy * dy);
            if (len < 1e-8f) continue;
            const float nr = dy / len, ny = -dr / len;
            for (int s = 0; s < segments; ++s) {
                const float a0 = 6.2831853f * s / segments;
                const float a1 = 6.2831853f * (s + 1) / segments;
                auto radial = [&](float a) { return V3{std::cos(a), 0.0f, std::sin(a)}; };
                auto point = [&](float r, float y, float a) {
                    const V3 rad = radial(a);
                    return V3{rad.x * r, y, rad.z * r};
                };
                auto normal = [&](float a) { return V3{radial(a).x * nr, ny, radial(a).z * nr}; };
                const V3 p00 = point(r0, y0, a0), p01 = point(r0, y0, a1);
                const V3 p10 = point(r1, y1, a0), p11 = point(r1, y1, a1);
                const V3 n0 = normal(a0), n1 = normal(a1);
                vertex(p00, n0, color); vertex(p11, n1, color); vertex(p01, n1, color);
                vertex(p00, n0, color); vertex(p10, n0, color); vertex(p11, n1, color);
            }
        }
    }
};

// ---------------------------------------------------------------------------
// 5x7 bitmap font and 2D HUD helpers
// ---------------------------------------------------------------------------
struct GlyphInfo {
    float u0{}, v0{}, u1{}, v1{};
    float advance{};
    bool valid{};
};
struct FontAtlasInfo {
    std::array<GlyphInfo, 95> glyphs{};
    float cellWidth{36.0f}, cellHeight{40.0f};
};
constexpr float fontAtlasWidth = 1024.0f;
constexpr float fontAtlasHeight = 256.0f;

void addRect(Builder& b, float x, float y, float w, float h, Color c) {
    b.vertex({x, y, 0}, {0, 0, 1}, c);
    b.vertex({x + w, y, 0}, {0, 0, 1}, c);
    b.vertex({x + w, y + h, 0}, {0, 0, 1}, c);
    b.vertex({x, y, 0}, {0, 0, 1}, c);
    b.vertex({x + w, y + h, 0}, {0, 0, 1}, c);
    b.vertex({x, y + h, 0}, {0, 0, 1}, c);
}

void addLine(Builder& b, float x0, float y0, float x1, float y1, float thickness, Color c) {
    const float dx = x1 - x0, dy = y1 - y0;
    const float length = std::sqrt(dx * dx + dy * dy);
    if (length < 1e-5f) return;
    const float nx = -dy / length * thickness * 0.5f;
    const float ny = dx / length * thickness * 0.5f;
    const V3 n{0, 0, 1};
    b.vertex({x0 + nx, y0 + ny, 0}, n, c);
    b.vertex({x1 + nx, y1 + ny, 0}, n, c);
    b.vertex({x1 - nx, y1 - ny, 0}, n, c);
    b.vertex({x0 + nx, y0 + ny, 0}, n, c);
    b.vertex({x1 - nx, y1 - ny, 0}, n, c);
    b.vertex({x0 - nx, y0 - ny, 0}, n, c);
}

void addText(Builder& b, const FontAtlasInfo& font, float x, float y, float scale,
             const std::string& text, Color color) {
    const float quadHeight = scale * 11.0f;
    const float scaleFactor = quadHeight / font.cellHeight;
    float cursor = x;
    for (char ch : text) {
        if (ch < 32 || ch > 126) ch = ' ';
        const auto& glyph = font.glyphs[static_cast<std::size_t>(ch - 32)];
        if (glyph.valid && ch != ' ') {
            const float w = glyph.advance * scaleFactor;
            const V3 n{0.0f, 0.0f, 1.0f};
            Vtx a{{cursor, y, 0}, {n.x, n.y, n.z}, {color.r, color.g, color.b, color.a},
                  {glyph.u0, glyph.v0}, color.rough, color.metal};
            Vtx bb{{cursor + w, y, 0}, {n.x, n.y, n.z}, {color.r, color.g, color.b, color.a},
                   {glyph.u1, glyph.v0}, color.rough, color.metal};
            Vtx c{{cursor + w, y + quadHeight, 0}, {n.x, n.y, n.z}, {color.r, color.g, color.b, color.a},
                  {glyph.u1, glyph.v1}, color.rough, color.metal};
            Vtx d{{cursor, y + quadHeight, 0}, {n.x, n.y, n.z}, {color.r, color.g, color.b, color.a},
                  {glyph.u0, glyph.v1}, color.rough, color.metal};
            b.textVertices.push_back(a); b.textVertices.push_back(bb); b.textVertices.push_back(c);
            b.textVertices.push_back(a); b.textVertices.push_back(c); b.textVertices.push_back(d);
        }
        cursor += glyph.advance * scaleFactor;
    }
}
float textWidth(const FontAtlasInfo& font, const std::string& text, float scale) {
    const float scaleFactor = (scale * 11.0f) / font.cellHeight;
    float width = 0.0f;
    for (char ch : text) {
        if (ch < 32 || ch > 126) ch = ' ';
        width += font.glyphs[static_cast<std::size_t>(ch - 32)].advance * scaleFactor;
    }
    return width;
}
std::string fixed(double value, int decimals = 0) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::fixed << std::setprecision(decimals) << value;
    return out.str();
}

void addDisc(Builder& b, float cx, float cy, float radius, Color c, int segments = 16) {
    const V3 n{0, 0, 1};
    for (int i = 0; i < segments; ++i) {
        const float a0 = 6.283185307f * static_cast<float>(i) / static_cast<float>(segments);
        const float a1 = 6.283185307f * static_cast<float>(i + 1) / static_cast<float>(segments);
        b.vertex({cx + std::cos(a0) * radius, cy + std::sin(a0) * radius, 0}, n, c);
        b.vertex({cx + std::cos(a1) * radius, cy + std::sin(a1) * radius, 0}, n, c);
        b.vertex({cx, cy, 0}, n, c);
    }
}

// Annular sector in HUD screen space (degrees: 0 right, 90 down, 270 up).
void addArcBand(Builder& b, float cx, float cy, float rInner, float rOuter, float startDeg, float endDeg,
                Color c, int segments) {
    if (!(rOuter > rInner) || segments < 1) return;
    const V3 n{0, 0, 1};
    const float a0 = startDeg * 0.017453292519943295f;
    const float a1 = endDeg * 0.017453292519943295f;
    for (int i = 0; i < segments; ++i) {
        const float t0 = a0 + (a1 - a0) * static_cast<float>(i) / static_cast<float>(segments);
        const float t1 = a0 + (a1 - a0) * static_cast<float>(i + 1) / static_cast<float>(segments);
        const float c0 = std::cos(t0), s0 = std::sin(t0);
        const float c1 = std::cos(t1), s1 = std::sin(t1);
        const float ix0 = cx + c0 * rInner, iy0 = cy + s0 * rInner;
        const float ox0 = cx + c0 * rOuter, oy0 = cy + s0 * rOuter;
        const float ix1 = cx + c1 * rInner, iy1 = cy + s1 * rInner;
        const float ox1 = cx + c1 * rOuter, oy1 = cy + s1 * rOuter;
        b.vertex({ix0, iy0, 0}, n, c);
        b.vertex({ox0, oy0, 0}, n, c);
        b.vertex({ox1, oy1, 0}, n, c);
        b.vertex({ix0, iy0, 0}, n, c);
        b.vertex({ox1, oy1, 0}, n, c);
        b.vertex({ix1, iy1, 0}, n, c);
    }
}

void addGaugeNeedle(Builder& b, float cx, float cy, float angleDeg, float tail, float length,
                    float halfWidth, Color c) {
    constexpr float toRad = 0.017453292519943295f;
    const float a = angleDeg * toRad;
    const float dx = std::cos(a), dy = std::sin(a);
    const float nx = -dy, ny = dx;
    const V3 n{0, 0, 1};
    auto v = [&](float x, float y) { b.vertex({x, y, 0}, n, c); };
    const float tipX = cx + dx * length, tipY = cy + dy * length;
    const float tailX = cx - dx * tail, tailY = cy - dy * tail;
    // Tapered blade from a compact hub base to the tip.
    v(tipX, tipY);
    v(cx + nx * halfWidth, cy + ny * halfWidth);
    v(cx - nx * halfWidth, cy - ny * halfWidth);
    // Short counterweight tail behind the pivot.
    v(cx - nx * halfWidth, cy - ny * halfWidth);
    v(cx + nx * halfWidth, cy + ny * halfWidth);
    v(tailX + nx * halfWidth * 0.72f, tailY + ny * halfWidth * 0.72f);
    v(cx - nx * halfWidth, cy - ny * halfWidth);
    v(tailX + nx * halfWidth * 0.72f, tailY + ny * halfWidth * 0.72f);
    v(tailX - nx * halfWidth * 0.72f, tailY - ny * halfWidth * 0.72f);
}

void addDiamond(Builder& b, float cx, float cy, float radius, Color c) {
    const V3 n{0, 0, 1};
    const V3 top{cx, cy - radius, 0}, right{cx + radius, cy, 0};
    const V3 bottom{cx, cy + radius, 0}, left{cx - radius, cy, 0};
    b.vertex(top, n, c); b.vertex(right, n, c); b.vertex(bottom, n, c);
    b.vertex(top, n, c); b.vertex(bottom, n, c); b.vertex(left, n, c);
}

void addDashedLine(Builder& b, float x0, float y0, float x1, float y1, float thickness,
                   float dash, float gap, Color c) {
    const float dx = x1 - x0, dy = y1 - y0;
    const float length = std::sqrt(dx * dx + dy * dy);
    if (length < 1e-4f || dash <= 0.0f) return;
    const float ux = dx / length, uy = dy / length;
    for (float t = 0.0f; t < length; t += dash + gap) {
        const float end = std::min(length, t + dash);
        addLine(b, x0 + ux * t, y0 + uy * t, x0 + ux * end, y0 + uy * end, thickness, c);
    }
}

void addPolyline(Builder& b, const std::vector<std::pair<float, float>>& points,
                 float thickness, Color color) {
    if (points.empty()) return;
    if (points.size() == 1) {
        addDisc(b, points.front().first, points.front().second, thickness * 0.7f, color, 12);
        return;
    }
    for (std::size_t i = 0; i + 1 < points.size(); ++i)
        addLine(b, points[i].first, points[i].second, points[i + 1].first, points[i + 1].second, thickness, color);
    if (thickness >= 1.5f) {
        for (const auto& point : points)
            addDisc(b, point.first, point.second, thickness * 0.5f, color, 8);
    }
}

double niceAxisMaximum(double peak) {
    if (!(peak > 1e-9) || !std::isfinite(peak)) return 1.0;
    const double target = peak * 1.06;
    const double rawStep = target / 4.0;
    const double exponent = std::floor(std::log10(rawStep));
    const double base = std::pow(10.0, exponent);
    const double fraction = rawStep / base;
    static constexpr double nice[] = {1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 7.5, 8.0, 10.0};
    double chosen = 10.0;
    for (double candidate : nice) {
        if (fraction <= candidate + 1e-9) { chosen = candidate; break; }
    }
    return chosen * base * 4.0;
}

struct DynoCurveStat {
    bool valid{};
    double torqueNm{}, torqueRpm{}, powerW{}, powerRpm{};
};

// Modular track-world and minimap helpers live in included implementation
// headers so the drive loop/HUD changes stay small and merge-friendly.
#include "drive_track_visuals.hpp"
#include "drive_minimap.hpp"

struct EngineOperatingState {
    bool cycleValid{};
    double cycleRpm{}, cycleTorqueNm{}, cyclePowerW{};
    double cycleTime{};
    double instantaneousRpm{}, instantaneousTorqueNm{}, instantaneousPowerW{};
};

struct DynoView {
    std::string key;
    std::string engineId;
    std::string engineLabel;
    double idleRpm{850.0}, limitRpm{8250.0};
    std::vector<DynoCurvePoint> points;
    double progress{};
    bool complete{};
    bool computing{};
    bool valid{};
    bool error{};
};

struct DynoSharedState {
    std::string key;
    DynoCurve curve;
    bool computing{};
    bool complete{};
    bool cached{};
    std::string error;
};

DynoCurveStat dynoStatsFromPoints(const std::vector<DynoCurvePoint>& points) {
    DynoCurveStat stats;
    for (const auto& point : points) {
        if (!stats.valid) {
            stats.valid = true;
            stats.torqueNm = point.torqueNm; stats.torqueRpm = point.rpm;
            stats.powerW = point.powerW; stats.powerRpm = point.rpm;
        } else {
            if (point.torqueNm > stats.torqueNm) { stats.torqueNm = point.torqueNm; stats.torqueRpm = point.rpm; }
            if (point.powerW > stats.powerW) { stats.powerW = point.powerW; stats.powerRpm = point.rpm; }
        }
    }
    return stats;
}

// ---------------------------------------------------------------------------
// Worker session, audio and snapshot publication
// ---------------------------------------------------------------------------
struct VisualEngineInfo {
    bool valid{};
    int count{};
    double idleRpm{850.0}, limitRpm{8250.0};
    double stroke{}, rod{}, bankAngle{}, bore{0.0845}, finalDrive{3.73};
    DriveLayout layout{DriveLayout::allWheelDrive};
    int intakeBranches{1}, intakePlenums{1};
    double intakeDiameter{0.043}, exhaustDiameter{0.039}, throttleDiameter{0.079}, airboxDiameter{0.083};
    double tailDiameter{0.062}, mufflerLength{0.26}, mufflerDiameter{0.108}, collectorVolume{0.0011};
    double resonatorLength{0.14}, resonatorDiameter{0.024}, crossover{}, crossoverDiameter{0.044};
    ValveTiming intake{}, exhaust{};
    std::array<double, 16> station{}, bankAngleCyl{}, phase{};
    std::array<int, 16> cylinderBank{};
};

std::string engineLabelFor(const VisualEngineInfo& info) {
    if (!info.valid || info.count <= 0) return "V8";
    if (info.count == 6 && std::abs(std::abs(info.bankAngle) - 180.0) < 1e-6) return "BOXER-6";
    if (info.count == 6 && std::abs(info.bankAngle) < 1e-6) return "INLINE-6";
    if (info.count == 4 && std::abs(info.bankAngle) < 1e-6) return "INLINE-4";
    if (info.count == 8) return "V8";
    return std::to_string(info.count) + "-CYL";
}

constexpr float engineButtonX = 18.0f;
constexpr float engineButtonY = 80.0f;
constexpr float engineButtonWidth = 282.0f;
constexpr float engineButtonHeight = 46.0f;
constexpr float gearboxButtonX = 18.0f;
constexpr float gearboxButtonY = 136.0f;
constexpr float gearboxButtonWidth = 282.0f;
constexpr float gearboxButtonHeight = 46.0f;
constexpr float dynoButtonX = 18.0f;
constexpr float dynoButtonY = 192.0f;
constexpr float dynoButtonWidth = 282.0f;
constexpr float dynoButtonHeight = 46.0f;
constexpr float gaugeButtonX = 18.0f;
constexpr float gaugeButtonY = 248.0f;
constexpr float gaugeButtonWidth = 282.0f;
constexpr float gaugeButtonHeight = 46.0f;
constexpr float trackButtonX = 18.0f;
constexpr float trackButtonY = 304.0f;
constexpr float trackButtonWidth = 282.0f;
constexpr float trackButtonHeight = 46.0f;
constexpr float drivelineButtonX = 18.0f;
constexpr float drivelineButtonY = 360.0f;
constexpr float drivelineButtonWidth = 282.0f;
constexpr float drivelineButtonHeight = 46.0f;
constexpr float assistButtonX = 18.0f;
constexpr float assistButtonY = 416.0f;
constexpr float assistButtonWidth = 282.0f;
constexpr float assistButtonHeight = 46.0f;

struct Options {
    std::filesystem::path config, preset, ghost, log, capture, ir;
    std::string engine;
    double seconds{};
    unsigned threads{};
    bool autopilot{};
    bool cuda{};
    bool hideDyno{};
    bool hideGauges{};
    GraphicsQuality quality{GraphicsQuality::high};
    unsigned dynoThreads{}; // 0 = automatic background worker count
    GearboxType gearbox{GearboxType::dct};
    bool gearboxExplicit{};
    TrackId track{TrackId::oval};
    bool trackExplicit{};
    DriveLayout driveline{DriveLayout::allWheelDrive};
    bool drivelineExplicit{};
    DriveAssistSettings assists{};
    int camera{}; // 0 chase, 1 front, 2 orbit, 3 engine
    AudioOptions audio = audioDefaultOptions();
    SteeringOverrides steeringOverrides;
};

struct SharedInput {
    std::mutex mutex;
    // Analog gamepad axes bypass the keyboard filter and remain direct.
    double analogThrottle{}, analogBrake{}, analogSteer{};
    double handbrake{};
    double clutch{1.0}; // 0 pressed/disengaged .. 1 released
    // Raw digital keyboard key states shaped in physical time inside the
    // physics worker (independent of render frame rate/hitches).
    bool keyLeft{}, keyRight{}, keyThrottle{}, keyBrake{};
    bool resetKeyboard{};
    bool shiftUp{}, shiftDown{}, reset{}, reverse{};
    DriveAssistSettings assists{};
    bool assistsDirty{};
};

struct SharedOutput {
    std::mutex mutex;
    DriveTelemetry telemetry;
    VehicleState vehicle;
    Track::Projection projection;
    EngineState engine;
    WheelDrivelineOutput driveline;
    VisualEngineInfo visual;
    EngineOperatingState operating;
    int gear{1};
    double totalRatio{};
    double throughput{};
    std::string error;
    bool ready{};
    Clock::time_point publishTime{};
};

// Lock-free single-producer/single-consumer queue carrying engine states and
// tire-slip excitation from the physics thread to the audio thread. Decoupling
// audio synthesis keeps the acoustics chain off the physics critical path
// while preserving the exact monotonic state sequence consumed by Acoustics.
struct AudioPacket {
    EngineState engine;
    double tireExcitation{};
    double speed{};
};

class AudioPacketRing {
public:
    AudioPacketRing() : buffer_(capacity) {}
    bool push(const AudioPacket& packet) {
        const auto tail = tail_.load(std::memory_order_relaxed);
        while (tail - head_.load(std::memory_order_acquire) >= capacity) {
            if (closed_.load(std::memory_order_acquire)) return false;
            std::this_thread::yield();
        }
        buffer_[tail & mask] = packet;
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }
    bool pop(AudioPacket& packet) {
        const auto head = head_.load(std::memory_order_relaxed);
        if (head == tail_.load(std::memory_order_acquire)) return false;
        packet = buffer_[head & mask];
        head_.store(head + 1, std::memory_order_release);
        return true;
    }
    void close() {
        closed_.store(true, std::memory_order_release);
        while (!pop(scratch_)) {
            if (head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire)) break;
            std::this_thread::yield();
        }
    }

private:
    static constexpr std::uint64_t capacity = 8192;
    static constexpr std::uint64_t mask = capacity - 1;
    std::vector<AudioPacket> buffer_;
    std::atomic<std::uint64_t> head_{};
    std::atomic<std::uint64_t> tail_{};
    std::atomic<bool> closed_{};
    AudioPacket scratch_{};
};

struct Worker {
    Worker(const Options& options, DrivePreset preset, AudioQueue& audio, std::shared_ptr<SharedInput> input,
           std::shared_ptr<SharedOutput> output)
        : options_(options), preset_(std::move(preset)), audio_(audio), input_(std::move(input)),
          output_(std::move(output)) {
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
            LapGhost ghost;
            const bool useGhost = !options_.ghost.empty();
            if (useGhost && std::filesystem::exists(options_.ghost)) ghost = loadLapGhost(options_.ghost);
            DriveOptions driveOptions;
            driveOptions.gearbox = options_.gearbox;
            driveOptions.threads = options_.threads;
            driveOptions.cuda = options_.cuda;
            driveOptions.seededBestLap = ghost.lapTime;
            applySteeringOptions(driveOptions, preset_.steering);
            driveOptions.tractionControl = options_.assists.tractionControl;
            driveOptions.antiLockBrakes = options_.assists.antiLockBrakes;
            driveOptions.stabilityAssist = options_.assists.stabilityAssist;
            driveOptions.steeringYawRateAssist = options_.assists.steeringYawRateAssist;
            driveOptions.autoHold = options_.assists.autoHold;
            driveOptions.idleAssist = options_.assists.idleAssist;
            DriveSession session(std::move(config), std::move(preset_.driveline), std::move(preset_.vehicle),
                                 std::move(preset_.track), driveOptions);
            LapGhostRecorder ghostRecorder(ghost);
            VisualEngineInfo visual;
            visual.valid = true;
            visual.count = session.engine().state().cylinderCount;
            visual.stroke = session.engine().config().stroke;
            visual.rod = session.engine().config().rod;
            visual.bankAngle = session.engine().config().bankAngle;
            visual.bore = session.engine().config().bore;
            visual.finalDrive=session.driveline().config().finalDrive;
            visual.layout=session.driveline().config().layout;
            const auto& engineConfig=session.engine().config();
            visual.idleRpm=engineConfig.idleRpm;
            visual.limitRpm=engineConfig.limitRpm;
            visual.intakeBranches=engineConfig.intakeBranches();
            visual.intakePlenums=engineConfig.intakePlenums();
            visual.intakeDiameter=engineConfig.intakeDiameter;
            visual.exhaustDiameter=engineConfig.exhaustDiameter;
            visual.throttleDiameter=engineConfig.throttleDiameter;
            visual.airboxDiameter=engineConfig.airboxDiameter;
            visual.tailDiameter=engineConfig.tailDiameter;
            visual.mufflerLength=engineConfig.mufflerLength;
            visual.mufflerDiameter=engineConfig.mufflerDiameter;
            visual.collectorVolume=engineConfig.collectorVolume;
            visual.resonatorLength=engineConfig.resonatorLength;
            visual.resonatorDiameter=engineConfig.resonatorDiameter;
            visual.crossover=engineConfig.crossover;
            visual.crossoverDiameter=engineConfig.crossoverDiameter;
            visual.intake = session.engine().config().intake;
            visual.exhaust = session.engine().config().exhaust;
            const auto layout = geometry(session.engine().config());
            for (std::size_t i = 0; i < layout.size() && i < visual.station.size(); ++i) {
                visual.station[i] = layout[i].station;
                visual.bankAngleCyl[i] = layout[i].bankAngle;
                visual.phase[i] = layout[i].phase;
                visual.cylinderBank[i] = layout[i].bank;
            }
            {
                std::lock_guard lock(output_->mutex);
                output_->visual = visual;
            }
            AcousticsSetup audioSetup;
            audioSetup.rate = deviceRate;
            audioSetup.listenerDistance = 1.65;
            audioSetup.listenerOffset = 0.0;
            audioSetup.impulseResponse = options_.ir;
            audioSetup.options = options_.audio;
            auto mixerPtr = makeAcoustics(session.engine().config(), audioSetup);
            Acoustics& mixer = *mixerPtr;
            const auto begin = Clock::now();
            const double simulatedStart = session.time();
            constexpr double lead = 0.12;
            auto lastPublish = begin;
            CycleAverage cycleAverage;
            EngineOperatingState operating;
            double previousStateTime{};
            std::jthread audioThread([&](std::stop_token audioStop) {
                try {
                    TireAudio tireAudio(deviceRate);
                    AudioPacket packet;
                    for (;;) {
                        if (!stateRing_.pop(packet)) {
                            if (audioStop.stop_requested()) break;
                            std::this_thread::yield();
                            continue;
                        }
                        tireAudio.excite(packet.tireExcitation, packet.speed);
                        const auto frames = mixer.update(packet.engine);
                        for (int i = 0; i < frames.count; ++i) {
                            auto frame = frames.values[i];
                            if constexpr (tireSquealMixEnabled) {
                                const auto squeal = tireAudio.sample();
                                frame.left += squeal.left;
                                frame.right += squeal.right;
                            }
                            if (audio_.size() < 16384) audio_.push(frame);
                        }
                    }
                } catch (const std::exception& cause) {
                    std::lock_guard lock(output_->mutex);
                    if (output_->error.empty()) output_->error = cause.what();
                }
                stateRing_.close();
            });
            KeyboardInputFilter keyboardFilter;
            while (!stop.stop_requested()) {
                DriverInput input;
                bool applyAssists = false;
                DriveAssistSettings requestedAssists;
                KeyboardInputRaw rawKeys;
                double analogThrottle{}, analogBrake{}, analogSteer{};
                bool resetKeyboard{};
                {
                    std::lock_guard lock(input_->mutex);
                    analogThrottle = input_->analogThrottle;
                    analogBrake = input_->analogBrake;
                    analogSteer = input_->analogSteer;
                    input.handbrake = input_->handbrake;
                    input.clutch = input_->clutch;
                    input.shiftUp = input_->shiftUp;
                    input.shiftDown = input_->shiftDown;
                    input.reset = input_->reset;
                    input.reverse = input_->reverse;
                    rawKeys.steerLeft = input_->keyLeft;
                    rawKeys.steerRight = input_->keyRight;
                    rawKeys.throttle = input_->keyThrottle;
                    rawKeys.brake = input_->keyBrake;
                    resetKeyboard = input_->resetKeyboard;
                    input_->resetKeyboard = false;
                    input_->shiftUp = input_->shiftDown = input_->reset = input_->reverse = false;
                    if (input_->assistsDirty) {
                        requestedAssists = input_->assists;
                        input_->assistsDirty = false;
                        applyAssists = true;
                    }
                }
                if (applyAssists) session.setAssists(requestedAssists);
                if (resetKeyboard) keyboardFilter.reset();
                if (options_.autopilot) input = autopilotInput(session);
                const auto now = Clock::now();
                const double elapsed = std::chrono::duration<double>(now - begin).count();
                const double targetTime = simulatedStart + elapsed + lead;
                if (session.time() < targetTime - 1e-9) {
                    const double chunk = std::min(targetTime - session.time(), 0.006);
                    if (!options_.autopilot) {
                        // Update the keyboard shaping filter with simulated
                        // physics time, not render frame time, so 30/60/144 Hz
                        // rendering and frame hitches behave consistently.
                        const auto keys = keyboardFilter.update(rawKeys, chunk);
                        input.throttle = std::max(keys.throttle, analogThrottle);
                        input.brake = std::max(keys.brake, analogBrake);
                        input.steer = std::clamp(keys.steer + analogSteer, -1.0, 1.0);
                    }
                    session.advance(input, chunk, [&](const EngineState& state) {
                        const auto& vehicle = session.vehicleState();
                        stateRing_.push({state,
                                         tireSquealExcitation(vehicle.slipRatio, vehicle.slipAngle, vehicle.speed()),
                                         vehicle.speed()});
                        const double stateDt = state.time - previousStateTime;
                        previousStateTime = state.time;
                        if (!(stateDt > 0.0) || stateDt > 0.05 || state.rpm() < 30.0) {
                            cycleAverage.reset();
                            operating.cycleValid = false;
                        } else {
                            CycleAverage::Result result;
                            if (cycleAverage.update(state, stateDt, result)) {
                                operating.cycleValid = true;
                                operating.cycleRpm = result.rpm;
                                operating.cycleTorqueNm = result.torqueNm;
                                operating.cyclePowerW = result.powerW;
                                operating.cycleTime = state.time;
                            }
                        }
                        operating.instantaneousRpm = state.rpm();
                        operating.instantaneousTorqueNm = state.shaftTorque;
                        operating.instantaneousPowerW = state.shaftTorque * state.omega;
                    });
                    if (useGhost && ghostRecorder.observe(session))
                        saveLapGhost(ghostRecorder.best(), options_.ghost);
                }
                const auto publishNow = Clock::now();
                const double publishInterval = std::chrono::duration<double>(publishNow - lastPublish).count();
                if (publishInterval >= 0.012) {
                    lastPublish = publishNow;
                    std::lock_guard lock(output_->mutex);
                    output_->telemetry = session.telemetry();
                    output_->vehicle = session.vehicleState();
                    output_->projection = session.projection();
                    output_->engine = session.engineState();
                    output_->operating = operating;
                    output_->driveline = session.drivelineWheels();
                    output_->gear = session.gear();
                    output_->totalRatio = session.driveline().config().totalRatio(session.gear());
                    output_->throughput = elapsed > 0.05
                        ? std::clamp((session.time() - simulatedStart - lead) / elapsed, 0.0, 4.0)
                        : 1.0;
                    output_->publishTime = publishNow;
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
    DrivePreset preset_;
    AudioQueue& audio_;
    AudioPacketRing stateRing_;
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
    EngineOperatingState operating;
    Track::Surface surface;
    int gear{1};
    double totalRatio{};
    double throughput{};
    double audioLatencyMs{-1};
    std::uint64_t audioUnderruns{};
    std::uint64_t audioDrains{};
    double fps{};
    double frameMsAvg{}, frameMsMax{}, frameMsP99{};
    double renderMsAvg{}, renderMsMax{};
    Clock::time_point publishTime{};
    double engineAngle{};
    std::string error;
    bool ready{};
};

struct CameraSettings {
    int mode{};
    float orbitYaw{2.35f};
    float orbitPitch{0.30f};
    float orbitDistance{5.8f};
};

class Renderer {
public:
    Renderer(HWND window, const TrackConfig& trackConfig, const VehicleConfig& vehicleConfig,
             TrackId trackId = TrackId::oval, GraphicsQuality quality = GraphicsQuality::high)
        : window_(window), quality_(quality), qualitySettings_(graphicsQualitySettings(quality)) {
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
        if (swapInterval) {
            swapInterval(0);
            vsync_ = false;
        }
        const auto* rendererName = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
        const auto* versionName = reinterpret_cast<const char*>(glGetString(GL_VERSION));
        driver_ = std::string(rendererName ? rendererName : "unknown") + " | OpenGL " + (versionName ? versionName : "unknown");
        gl_ = std::make_unique<GL3>();
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        program_ = linkProgram(sceneVertexShader, sceneFragmentShader);
        skyProgram_ = linkProgram(skyVertexShader, skyFragmentShader);
        depthProgram_ = linkProgram(depthVertexShader, depthFragmentShader);
        uModel_ = gl_->GetUniformLocation(program_, "uModel");
        uMVP_ = gl_->GetUniformLocation(program_, "uMVP");
        uLightVP_ = gl_->GetUniformLocation(program_, "uLightVP");
        uLightVPFar_ = gl_->GetUniformLocation(program_, "uLightVPFar");
        uEye_ = gl_->GetUniformLocation(program_, "uEye");
        uLight_ = gl_->GetUniformLocation(program_, "uLightDir");
        uFogColor_ = gl_->GetUniformLocation(program_, "uFogColor");
        uSkyZenith_ = gl_->GetUniformLocation(program_, "uSkyZenith");
        uFogDensity_ = gl_->GetUniformLocation(program_, "uFogDensity");
        uAlpha_ = gl_->GetUniformLocation(program_, "uAlpha");
        uUnlit_ = gl_->GetUniformLocation(program_, "uUnlit");
        uTextMode_ = gl_->GetUniformLocation(program_, "uTextMode");
        uContactNormal_=gl_->GetUniformLocation(program_,"uContactNormal");
        uContactOffset_=gl_->GetUniformLocation(program_,"uContactOffset");
        uUseShadow_ = gl_->GetUniformLocation(program_, "uUseShadow");
        uUseFarShadow_ = gl_->GetUniformLocation(program_, "uUseFarShadow");
        uDirectOutput_ = gl_->GetUniformLocation(program_, "uDirectOutput");
        uNearPcfRadius_ = gl_->GetUniformLocation(program_, "uNearPcfRadius");
        uFarPcfRadius_ = gl_->GetUniformLocation(program_, "uFarPcfRadius");
        uShadowTexel_ = gl_->GetUniformLocation(program_, "uShadowTexel");
        uShadowFarTexel_ = gl_->GetUniformLocation(program_, "uShadowFarTexel");
        uFarNormalOffset_ = gl_->GetUniformLocation(program_, "uFarNormalOffset");
        uFarBias_ = gl_->GetUniformLocation(program_, "uFarBias");
        uFarSlopeBias_ = gl_->GetUniformLocation(program_, "uFarSlopeBias");
        uShadowMap_ = gl_->GetUniformLocation(program_, "uShadowMap");
        uShadowMapFar_ = gl_->GetUniformLocation(program_, "uShadowMapFar");
        uFont_ = gl_->GetUniformLocation(program_, "uFont");
        skyHorizon_ = gl_->GetUniformLocation(skyProgram_, "uHorizon");
        skyZenith_ = gl_->GetUniformLocation(skyProgram_, "uZenith");
        skyLight_ = gl_->GetUniformLocation(skyProgram_, "uLightDir");
        skyCamForward_ = gl_->GetUniformLocation(skyProgram_, "uCamForward");
        skyCamRight_ = gl_->GetUniformLocation(skyProgram_, "uCamRight");
        skyCamUp_ = gl_->GetUniformLocation(skyProgram_, "uCamUp");
        skyProjScale_ = gl_->GetUniformLocation(skyProgram_, "uProjScale");
        skyProjShift_ = gl_->GetUniformLocation(skyProgram_, "uProjShift");
        skyDirect_ = gl_->GetUniformLocation(skyProgram_, "uDirect");
        depthMVP_ = gl_->GetUniformLocation(depthProgram_, "uMVP");
        depthContactNormal_=gl_->GetUniformLocation(depthProgram_,"uContactNormal");
        depthContactOffset_=gl_->GetUniformLocation(depthProgram_,"uContactOffset");
        gl_->GenVertexArrays(1, &staticVao_);
        gl_->GenBuffers(1, &staticVbo_);
        gl_->GenVertexArrays(1, &dynamicVao_);
        gl_->GenBuffers(1, &dynamicVbo_);
        gl_->GenVertexArrays(1, &skyVao_);
        configureVao(staticVao_, staticVbo_);
        configureVao(dynamicVao_, dynamicVbo_);
        createFontAtlas();
        shadowSize_ = qualitySettings_.shadowSize;
        createShadowTarget(shadowFbo_, shadowTex_, shadowSize_);
        farShadowEnabled_ = qualitySettings_.farShadows
            && createShadowTarget(shadowFarFbo_, shadowFarTex_, shadowSize_);
        std::string postError;
        if (!post_.initialize(gl_.get(), qualitySettings_, postError)) {
            graphicsFallback_ = true;
            graphicsError_ = postError;
        } else {
            post_.resize(width_, height_);
        }
        genQueries_ = glProcOptional<GenQueriesFn>("glGenQueries");
        beginQuery_ = glProcOptional<BeginQueryFn>("glBeginQuery");
        endQuery_ = glProcOptional<EndQueryFn>("glEndQuery");
        getQueryObjectiv_ = glProcOptional<GetQueryObjectivFn>("glGetQueryObjectiv");
        getQueryObjectui64v_ = glProcOptional<GetQueryObjectui64vFn>("glGetQueryObjectui64v");
        if (genQueries_ && beginQuery_ && endQuery_ && getQueryObjectiv_ && getQueryObjectui64v_) {
            genQueries_(3, gpuQueries_);
            gpuTimerAvailable_ = true;
        }
        config_ = vehicleConfig;
        rebuildTrack(trackConfig, trackId);
    }

    // Replace the static track environment and minimap without recreating the
    // OpenGL context. Static VAO/VBO handles are reused (no GL leaks on repeat
    // track switches) and all track-dependent caches are reset.
    void rebuildTrack(const TrackConfig& trackConfig, TrackId trackId) {
        buildStatic(trackConfig, trackId);
        track_ = std::make_unique<Track>(trackConfig);
        minimap_.build(*track_, trackDisplayLabel(trackId), trackIdName(trackId));
        skidMarks_.vertices.clear();
        skidActive_.fill(false);
        lastMarkCarValid_ = false;
        cameraInitialized_ = false;
        smoothedEye_ = smoothedTarget_ = {};
    }
    void clearGhost() {
        ghost_ = LapGhost{};
        ghostAvailable_ = false;
    }
    void setTrackChoiceLabel(std::string label) { trackChoiceLabel_ = std::move(label); }
    void setDrivelineChoiceLabel(std::string label) { drivelineChoiceLabel_ = std::move(label); }
    void setAssists(const DriveAssistSettings& settings) { assistSettings_ = settings; }
    void setGhost(LapGhost ghost) {
        ghost_ = std::move(ghost);
        ghostAvailable_ = !ghost_.samples.empty();
    }
    void resetEngineVisual() {
        carStaticBuilt_ = false;
        skidMarks_.vertices.clear();
        skidActive_.fill(false);
        lastMarkCarValid_ = false;
    }
    void setEngineChoiceLabel(std::string label) { engineChoiceLabel_ = std::move(label); }
    void setDynoView(const DynoView& view) { dynoView_ = view; }
    void setDynoVisible(bool visible) { dynoVisible_ = visible; }
    void setGaugesVisible(bool visible) { gaugesVisible_ = visible; }
    void setGearboxChoice(GearboxType type) {
        gearboxType_ = type;
        gearboxChoiceLabel_ = std::string(gearboxLabel(type));
    }
    ~Renderer() {
        if (context_) wglMakeCurrent(dc_, context_);
        if (gl_) {
            if (staticVao_) gl_->DeleteVertexArrays(1, &staticVao_);
            if (dynamicVao_) gl_->DeleteVertexArrays(1, &dynamicVao_);
            if (skyVao_) gl_->DeleteVertexArrays(1, &skyVao_);
            if (staticVbo_) gl_->DeleteBuffers(1, &staticVbo_);
            if (dynamicVbo_) gl_->DeleteBuffers(1, &dynamicVbo_);
            for (GLuint vao : {carStaticVao_, carStaticTransVao_, wheelVao_, tireVao_, caliperVao_})
                if (vao) gl_->DeleteVertexArrays(1, &vao);
            for (GLuint vbo : {carStaticVbo_, carStaticTransVbo_, wheelVbo_, tireVbo_, caliperVbo_})
                if (vbo) gl_->DeleteBuffers(1, &vbo);
            if (hudMapVao_) gl_->DeleteVertexArrays(1, &hudMapVao_);
            if (hudMapVbo_) gl_->DeleteBuffers(1, &hudMapVbo_);
            if (program_) gl_->DeleteProgram(program_);
            if (skyProgram_) gl_->DeleteProgram(skyProgram_);
            if (depthProgram_) gl_->DeleteProgram(depthProgram_);
            post_.destroy();
            if (fontTexture_) glDeleteTextures(1, &fontTexture_);
            if (shadowTex_) glDeleteTextures(1, &shadowTex_);
            if (shadowFbo_) gl_->DeleteFramebuffers(1, &shadowFbo_);
            if (shadowFarTex_) glDeleteTextures(1, &shadowFarTex_);
            if (shadowFarFbo_) gl_->DeleteFramebuffers(1, &shadowFarFbo_);
            if (gpuTimerAvailable_ && genQueries_) genQueries_(3, gpuQueries_);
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
        if (!graphicsFallback_) {
            post_.resize(width_, height_);
            if (post_.enabled()) post_.ensureTargets();
        }
    }

    void updateSkidMarks(const FrameState& frame) {
        const auto& v = frame.vehicle;
        const auto& surf = frame.surface;
        const float cx = static_cast<float>(v.x), cy = static_cast<float>(v.y);
        if (lastMarkCarValid_ && std::hypot(cx - lastMarkCarX_, cy - lastMarkCarY_) > 6.0f) {
            skidMarks_.vertices.clear();
            skidActive_.fill(false);
        }
        lastMarkCarX_ = cx;
        lastMarkCarY_ = cy;
        lastMarkCarValid_ = true;
        const bool onTrack = track_ && track_->onTrack(frame.projection.lateral);
        const double speed = frame.telemetry.speed;
        const float groundZ = static_cast<float>(surf.height);
        const double invNormalZ = 1.0 / std::max(0.25, surf.normalZ);
        auto groundAt = [&](float x, float y) {
            return groundZ + static_cast<float>(-surf.normalX * (x - cx) - surf.normalY * (y - cy)) * static_cast<float>(invNormalZ)
                 + 0.026f;
        };
        for (int i = 0; i < 4; ++i) {
            const auto index = static_cast<std::size_t>(i);
            const double lx = i < 2 ? config_.cgToFront : -config_.cgToRear;
            const double ly = (i == frontLeft || i == rearLeft) ? 0.5 * config_.trackWidth : -0.5 * config_.trackWidth;
            const Vec3 local = v.orientation.rotate({lx, ly, 0.0});
            const float wx = cx + static_cast<float>(local.x);
            const float wy = cy + static_cast<float>(local.y);
            const V3 current{wx, wy, groundAt(wx, wy)};
            const double slipRatio = std::abs(v.slipRatio[index]);
            const double slipAngle = std::abs(v.slipAngle[index]);
            const bool skidding = onTrack && speed > 3.0
                && (slipRatio > 0.22 || slipAngle > 0.17 || (slipRatio > 0.12 && slipAngle > 0.12));
            if (!skidding) {
                skidActive_[index] = false;
                continue;
            }
            if (skidActive_[index]) {
                const V3 previous = skidPrevious_[index];
                const float dx = current.x - previous.x, dy = current.y - previous.y;
                const float length = std::hypot(dx, dy);
                if (length > 0.015f && length < 4.0f) {
                    const float nx = -dy / length * 0.105f;
                    const float ny = dx / length * 0.105f;
                    const Color rubber{0.022f, 0.022f, 0.027f, 0.68f};
                    const V3 n{0, 0, 1};
                    const V3 p0{previous.x + nx, previous.y + ny, previous.z};
                    const V3 p1{previous.x - nx, previous.y - ny, previous.z};
                    const V3 p2{current.x - nx, current.y - ny, current.z};
                    const V3 p3{current.x + nx, current.y + ny, current.z};
                    auto quadVertex = [&](const V3& p) { skidMarks_.vertex(p, n, rubber); };
                    quadVertex(p0); quadVertex(p1); quadVertex(p2);
                    quadVertex(p0); quadVertex(p2); quadVertex(p3);
                }
            }
            skidPrevious_[index] = current;
            skidActive_[index] = true;
        }
        if (skidMarks_.vertices.size() > 18000) {
            const std::size_t excess = (skidMarks_.vertices.size() - 15000 + 5) / 6 * 6;
            skidMarks_.vertices.erase(skidMarks_.vertices.begin(), skidMarks_.vertices.begin()
                                      + std::min(excess, skidMarks_.vertices.size()));
        }
    }

    void draw(const FrameState& frame, const CameraSettings& camera, double frameDt) {
        if (gpuTimerAvailable_) {
            for (int i = 0; i < 3; ++i) {
                if (!gpuQueryPending_[i]) continue;
                GLint available = 0;
                getQueryObjectiv_(gpuQueries_[i], 0x8867, &available);
                if (available) {
                    unsigned long long nanoseconds = 0;
                    getQueryObjectui64v_(gpuQueries_[i], 0x8866, &nanoseconds);
                    gpuQueryPending_[i] = false;
                    const double sample = static_cast<double>(nanoseconds) * 1e-6;
                    if (gpuSkipNextSample_) {
                        gpuSkipNextSample_ = false;
                    } else if (sample > 0.0 && sample < 1000.0) {
                        gpuFrameMs = sample;
                        gpuAccum_ += sample;
                        ++gpuCount_;
                        gpuFrameMsAvg = gpuAccum_ / static_cast<double>(gpuCount_);
                        gpuFrameMsMax = std::max(gpuFrameMsMax, sample);
                        gpuFrameSamples = gpuCount_;
                    }
                }
            }
            const int index = gpuQueryCursor_;
            gpuQueryCursor_ = (gpuQueryCursor_ + 1) % 3;
            if (!gpuQueryPending_[index]) {
                beginQuery_(0x88BF, gpuQueries_[index]);
                gpuActiveQuery_ = index;
            } else {
                gpuActiveQuery_ = -1;
            }
        }
        animate(frame, frameDt);
        updateSkidMarks(frame);
        if (post_.enabled()) post_.ensureTargets();
        const bool usePost = post_.ready();
        if (!usePost && !graphicsFallback_) {
            graphicsFallback_ = true;
            if (graphicsError_.empty()) graphicsError_ = post_.errorText();
        }
        Camera c = makeCamera(frame, camera);
        const float aspect = static_cast<float>(width_) / static_cast<float>(height_);
        constexpr float nearPlane = 0.08f;
        constexpr float farPlane = 450.0f;
        M4 projection = M4::perspective(c.fov, aspect, nearPlane, farPlane);
        if(camera.mode!=0) projection.m[8]+=std::min(0.30f,342.0f/static_cast<float>(width_));
        const M4 view = M4::lookAt(c.eye, c.target, c.up);
        const M4 viewProjection = projection * view;
        const M4 invProjection = invertM4(projection);
        const V3 carPosition{static_cast<float>(frame.vehicle.x), static_cast<float>(frame.vehicle.y), static_cast<float>(frame.vehicle.z)};
        const M4 carPose = M4::pose(carPosition, frame.vehicle.orientation);

        ensureCarStaticMeshes(frame.visual);
        Builder carOpaque, carTransparent, worldOpaque, worldTransparent, hud, ghostBuilder;
        hud.vertices.reserve(4096);
        hud.textVertices.reserve(24576);
        const auto buildStart = Clock::now();
        buildCarDynamic(frame, carPose, carOpaque, carTransparent, worldOpaque, worldTransparent);
        addShadow(worldTransparent, frame);
        buildGhost(frame, ghostBuilder);
        profileBuildMs = std::chrono::duration<double>(Clock::now() - buildStart).count() * 1000.0;
        const auto shadowStart = Clock::now();

        const V3 lightDir = unit(V3{0.45f, -0.55f, 0.78f});
        const V3 shadowCenter = carPosition + V3{0, 0, 0.15f};
        const M4 lightView = M4::lookAt(shadowCenter + lightDir * 26.0f, shadowCenter, V3{0, 0, 1});
        const M4 lightProjection = M4::ortho3D(-5.0f, 5.0f, -5.0f, 5.0f, 18.0f, 36.0f);
        const M4 lightVP = lightProjection * lightView;
        const V3 farCenter = carPosition + V3{0, 0, 0.20f};
        const M4 farLightView = M4::lookAt(farCenter + lightDir * 72.0f, farCenter, V3{0, 0, 1});
        const M4 farLightProjection = M4::ortho3D(-60.0f, 60.0f, -60.0f, 60.0f, 15.0f, 125.0f);
        const M4 farLightVP = farLightProjection * farLightView;
        const bool useFarShadow = farShadowEnabled_ && shadowFarFbo_ != 0;
        if (shadowFbo_) {
            gl_->BindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
            glViewport(0, 0, shadowSize_, shadowSize_);
            glEnable(GL_DEPTH_TEST);
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
            glClear(GL_DEPTH_BUFFER_BIT);
            gl_->UseProgram(depthProgram_);
            drawShadowMesh(carStaticVao_, carStaticMesh_, carPose, lightVP);
            for (int i = 0; i < 4; ++i) {
                const auto index=static_cast<std::size_t>(i);
                drawShadowMesh(wheelVao_, wheelMesh_, frameWheelTransforms_[index], lightVP);
                drawShadowMesh(tireVao_,tireMesh_,frameWheelTransforms_[index],lightVP,contactNormal_[index],contactOffset_[index]);
                drawShadowMesh(caliperVao_, caliperMesh_, frameUprightTransforms_[static_cast<std::size_t>(i)], lightVP);
            }
            drawShadowBatch(carOpaque, carPose, lightVP);
            drawShadowBatch(worldOpaque, M4::identity(), lightVP);
        }
        if (useFarShadow) {
            gl_->BindFramebuffer(GL_FRAMEBUFFER, shadowFarFbo_);
            glViewport(0, 0, shadowSize_, shadowSize_);
            glEnable(GL_DEPTH_TEST);
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
            glClear(GL_DEPTH_BUFFER_BIT);
            gl_->UseProgram(depthProgram_);
            drawShadowMesh(staticVao_, staticMesh_, M4::identity(), farLightVP);
            drawShadowMesh(carStaticVao_, carStaticMesh_, carPose, farLightVP);
            for (int i = 0; i < 4; ++i) {
                const auto index=static_cast<std::size_t>(i);
                drawShadowMesh(wheelVao_, wheelMesh_, frameWheelTransforms_[index], farLightVP);
                drawShadowMesh(tireVao_,tireMesh_,frameWheelTransforms_[index],farLightVP,contactNormal_[index],contactOffset_[index]);
                drawShadowMesh(caliperVao_, caliperMesh_, frameUprightTransforms_[static_cast<std::size_t>(i)], farLightVP);
            }
            drawShadowBatch(carOpaque, carPose, farLightVP);
            drawShadowBatch(worldOpaque, M4::identity(), farLightVP);
        }

        profileShadowMs = std::chrono::duration<double>(Clock::now() - shadowStart).count() * 1000.0;
        const auto sceneStart = Clock::now();
        gl_->BindFramebuffer(GL_FRAMEBUFFER, usePost ? post_.sceneFbo() : 0);
        const int viewW = usePost ? post_.sceneWidth() : width_;
        const int viewH = usePost ? post_.sceneHeight() : height_;
        glViewport(0, 0, viewW, viewH);
        glClearColor(skyHorizonColor_.x, skyHorizonColor_.y, skyHorizonColor_.z, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        gl_->UseProgram(skyProgram_);
        gl_->Uniform3f(skyHorizon_, skyHorizonColor_.x, skyHorizonColor_.y, skyHorizonColor_.z);
        gl_->Uniform3f(skyZenith_, skyZenithColor_.x, skyZenithColor_.y, skyZenithColor_.z);
        gl_->Uniform3f(skyLight_, lightDir.x, lightDir.y, lightDir.z);
        const V3 camForward = unit(c.target - c.eye);
        const V3 camRight = unit(cross(camForward, c.up));
        const V3 camUp = cross(camRight, camForward);
        gl_->Uniform3f(skyCamForward_, camForward.x, camForward.y, camForward.z);
        gl_->Uniform3f(skyCamRight_, camRight.x, camRight.y, camRight.z);
        gl_->Uniform3f(skyCamUp_, camUp.x, camUp.y, camUp.z);
        gl_->Uniform2f(skyProjScale_, 1.0f / std::max(1e-5f, std::fabs(projection.m[0])),
                       1.0f / std::max(1e-5f, std::fabs(projection.m[5])));
        gl_->Uniform2f(skyProjShift_, projection.m[8], projection.m[9]);
        gl_->Uniform1i(skyDirect_, usePost ? 0 : 1);
        gl_->BindVertexArray(skyVao_);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        gl_->BindVertexArray(0);

        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        gl_->UseProgram(program_);
        gl_->ActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, useFarShadow ? shadowFarTex_ : 0);
        gl_->ActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, fontTexture_);
        gl_->ActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, shadowFbo_ ? shadowTex_ : 0);
        setupSceneUniforms(c.eye, lightVP, farLightVP, lightDir, shadowFbo_ != 0, useFarShadow, !usePost);
        drawMesh(staticVao_, staticMesh_, M4::identity(), viewProjection, 1.0f, false);
        drawMesh(carStaticVao_, carStaticMesh_, carPose, viewProjection, 1.0f, false);
        for (int i = 0; i < 4; ++i) {
            const auto index=static_cast<std::size_t>(i);
            drawMesh(wheelVao_, wheelMesh_, frameWheelTransforms_[index], viewProjection, 1.0f, false);
            drawMesh(tireVao_,tireMesh_,frameWheelTransforms_[index],viewProjection,1.0f,false,contactNormal_[index],contactOffset_[index]);
            drawMesh(caliperVao_, caliperMesh_, frameUprightTransforms_[static_cast<std::size_t>(i)], viewProjection, 1.0f, false);
        }
        drawBatch(carOpaque, carPose, viewProjection, 1.0f, false);
        drawBatch(worldOpaque, M4::identity(), viewProjection, 1.0f, false);
        glEnable(GL_BLEND);
        glDepthMask(GL_FALSE);
        drawMesh(carStaticTransVao_, carStaticTransMesh_, carPose, viewProjection, 1.0f, false);
        drawBatch(carTransparent, carPose, viewProjection, 1.0f, false);
        drawBatch(worldTransparent, M4::identity(), viewProjection, 1.0f, true);
        drawBatch(skidMarks_, M4::identity(), viewProjection, 1.0f, true);
        drawBatch(ghostBuilder, M4::identity(), viewProjection, 1.0f, false);
        glDepthMask(GL_TRUE);
        glDisable(GL_DEPTH_TEST);

        if (usePost) {
            const auto postStart = Clock::now();
            post_.execute(width_, height_, projection, invProjection, nearPlane, farPlane);
            profilePostMs = std::chrono::duration<double>(Clock::now() - postStart).count() * 1000.0;
        } else {
            glViewport(0, 0, width_, height_);
            profilePostMs = 0.0;
        }

        profileSceneMs = std::chrono::duration<double>(Clock::now() - sceneStart).count() * 1000.0;
        const auto hudStart = Clock::now();
        drawHud(frame, camera, hud);
        const M4 ortho = M4::ortho(0.0f, static_cast<float>(width_), static_cast<float>(height_), 0.0f);
        glViewport(0, 0, width_, height_);
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        gl_->UseProgram(program_);
        gl_->Uniform1i(uUseShadow_, 0);
        gl_->Uniform1i(uUseFarShadow_, 0);
        gl_->Uniform1f(uFogDensity_, 0.0f);
        const M4 identityMatrix = M4::identity();
        gl_->UniformMatrix4fv(uLightVP_, 1, GL_FALSE, identityMatrix.m);
        gl_->ActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, fontTexture_);
        gl_->ActiveTexture(GL_TEXTURE0);
        if (hudMapVisible_ && hudMapMesh_.count && hudMapVao_)
            drawMesh(hudMapVao_, hudMapMesh_, M4::identity(), ortho, 1.0f, true);
        drawBatch(hud, M4::identity(), ortho, 1.0f, true);
        if (!hud.textVertices.empty()) drawBatchText(hud.textVertices, M4::identity(), ortho);
        glDisable(GL_BLEND);
        glEnable(GL_DEPTH_TEST);
        profileHudMs = std::chrono::duration<double>(Clock::now() - hudStart).count() * 1000.0;
        if (gpuActiveQuery_ >= 0) {
            endQuery_(0x88BF);
            gpuQueryPending_[gpuActiveQuery_] = true;
            gpuActiveQuery_ = -1;
        }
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
    bool vsyncEnabled() const { return vsync_; }
    std::size_t skidVertexCount() const { return skidMarks_.vertices.size(); }
    std::size_t staticVertexCount() const { return static_cast<std::size_t>(std::max<GLsizei>(0, staticMesh_.count)); }
    double profileBuildMs{}, profileShadowMs{}, profileSceneMs{}, profilePostMs{}, profileHudMs{};
    double wheelCenterError{}, wheelSteerError{}, wheelCamberError{};
    double headerClearance{}, headerBendRadius{};
    int visualCollectorCount{},visualPrimaryCount{};
    double gpuFrameMs{}, gpuFrameMsAvg{}, gpuFrameMsMax{};
    int gpuFrameSamples{};
    bool gpuTimerAvailable_{};
    bool graphicsFallback_{};
    void resetGpuStats() {
        gpuFrameMs = gpuFrameMsAvg = gpuFrameMsMax = 0.0;
        gpuFrameSamples = 0;
        gpuAccum_ = 0.0;
        gpuCount_ = 0;
        gpuSkipNextSample_ = true;
    }
    const std::string& graphicsError() const { return graphicsError_; }
    const GraphicsQualitySettings& qualitySettings() const { return qualitySettings_; }
    bool postActive() const { return post_.ready() && !graphicsFallback_; }
    bool farShadowsActive() const { return farShadowEnabled_; }
    double profileSsaoMs() const { return post_.profileSsaoMs; }
    double profileBloomMs() const { return post_.profileBloomMs; }
    double profileCompositeMs() const { return post_.profileCompositeMs; }
    int renderWidth() const { return postActive() ? post_.sceneWidth() : width_; }
    int renderHeight() const { return postActive() ? post_.sceneHeight() : height_; }

private:
    struct Camera { V3 eye, target, up; float fov{1.03f}; };
    struct MeshInfo { GLsizei count{}; };

    using GenQueriesFn = void(APIENTRY*)(GLsizei, GLuint*);
    using BeginQueryFn = void(APIENTRY*)(GLenum, GLuint);
    using EndQueryFn = void(APIENTRY*)(GLenum);
    using GetQueryObjectivFn = void(APIENTRY*)(GLuint, GLenum, GLint*);
    using GetQueryObjectui64vFn = void(APIENTRY*)(GLuint, GLenum, unsigned long long*);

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
        gl_->EnableVertexAttribArray(3);
        gl_->VertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(stride), reinterpret_cast<void*>(offsetof(Vtx, uv)));
        gl_->EnableVertexAttribArray(4);
        gl_->VertexAttribPointer(4, 2, GL_FLOAT, GL_FALSE, static_cast<GLsizei>(stride), reinterpret_cast<void*>(offsetof(Vtx, rough)));
        gl_->BindVertexArray(0);
    }

    void createFontAtlas() {
        constexpr int atlasWidth = 1024, atlasHeight = 256;
        constexpr int cols = 26, cellW = 36, cellH = 40;
        BITMAPINFO info{};
        info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        info.bmiHeader.biWidth = atlasWidth;
        info.bmiHeader.biHeight = -atlasHeight;
        info.bmiHeader.biPlanes = 1;
        info.bmiHeader.biBitCount = 32;
        info.bmiHeader.biCompression = BI_RGB;
        void* bits = nullptr;
        const HDC memory = CreateCompatibleDC(nullptr);
        const HBITMAP bitmap = CreateDIBSection(memory, &info, DIB_RGB_COLORS, &bits, nullptr, 0);
        if (!memory || !bitmap || !bits) {
            if (bitmap) DeleteObject(bitmap);
            if (memory) DeleteDC(memory);
            throw std::runtime_error("could not create HUD font atlas");
        }
        const auto oldBitmap = SelectObject(memory, bitmap);
        std::memset(bits, 0, static_cast<std::size_t>(atlasWidth) * atlasHeight * 4);
        const HFONT font = CreateFontW(-34, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
            OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH, L"Segoe UI");
        const auto oldFont = SelectObject(memory, font);
        SetBkMode(memory, TRANSPARENT);
        SetTextColor(memory, RGB(255, 255, 255));
        fontInfo_ = {};
        fontInfo_.cellWidth = static_cast<float>(cellW);
        fontInfo_.cellHeight = static_cast<float>(cellH);
        for (int idx = 0; idx < 95; ++idx) {
            const wchar_t ch = static_cast<wchar_t>(32 + idx);
            SIZE size{};
            GetTextExtentPoint32W(memory, &ch, 1, &size);
            const int x = (idx % cols) * cellW;
            const int y = (idx / cols) * cellH;
            RECT cell{x, y, x + cellW, y + cellH};
            DrawTextW(memory, &ch, 1, &cell, DT_LEFT | DT_TOP | DT_SINGLELINE | DT_NOCLIP);
            auto& glyph = fontInfo_.glyphs[static_cast<std::size_t>(idx)];
            const float advance = static_cast<float>(std::max<int>(1, size.cx));
            glyph.advance = advance;
            glyph.u0 = static_cast<float>(x) / atlasWidth;
            glyph.v0 = static_cast<float>(y) / atlasHeight;
            glyph.u1 = static_cast<float>(x + std::min<int>(cellW, static_cast<int>(advance))) / atlasWidth;
            glyph.v1 = static_cast<float>(y + cellH) / atlasHeight;
            glyph.valid = true;
        }
        SelectObject(memory, oldFont);
        DeleteObject(font);
        glGenTextures(1, &fontTexture_);
        glBindTexture(GL_TEXTURE_2D, fontTexture_);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, atlasWidth, atlasHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, bits);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glBindTexture(GL_TEXTURE_2D, 0);
        SelectObject(memory, oldBitmap);
        DeleteObject(bitmap);
        DeleteDC(memory);
    }

    bool createShadowTarget(GLuint& fbo, GLuint& texture, int size) {
        glGenTextures(1, &texture);
        glBindTexture(GL_TEXTURE_2D, texture);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, size, size, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        gl_->GenFramebuffers(1, &fbo);
        gl_->BindFramebuffer(GL_FRAMEBUFFER, fbo);
        gl_->FramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, texture, 0);
        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);
        if (gl_->CheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
            gl_->BindFramebuffer(GL_FRAMEBUFFER, 0);
            gl_->DeleteFramebuffers(1, &fbo);
            fbo = 0;
            glDeleteTextures(1, &texture);
            texture = 0;
            return false;
        }
        gl_->BindFramebuffer(GL_FRAMEBUFFER, 0);
        return true;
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

    MeshInfo uploadMesh(GLuint& vao, GLuint& vbo, const Builder& builder) {
        if (builder.vertices.empty()) return {};
        if (!vao) {
            gl_->GenVertexArrays(1, &vao);
            gl_->GenBuffers(1, &vbo);
            configureVao(vao, vbo);
        }
        gl_->BindBuffer(GL_ARRAY_BUFFER, vbo);
        gl_->BufferData(GL_ARRAY_BUFFER, static_cast<std::ptrdiff_t>(builder.vertices.size() * sizeof(Vtx)),
                        builder.vertices.data(), GL_STATIC_DRAW);
        gl_->BindBuffer(GL_ARRAY_BUFFER, 0);
        return {static_cast<GLsizei>(builder.vertices.size())};
    }

    void drawShadowMesh(GLuint vao, const MeshInfo& mesh, const M4& model, const M4& lightVP,
                        V3 contact={},float offset=0) {
        if (!mesh.count || !vao) return;
        gl_->BindVertexArray(vao);
        gl_->UseProgram(depthProgram_);
        const M4 mvp = lightVP * model;
        gl_->UniformMatrix4fv(depthMVP_, 1, GL_FALSE, mvp.m);
        gl_->Uniform3f(depthContactNormal_,contact.x,contact.y,contact.z);
        gl_->Uniform1f(depthContactOffset_,offset);
        glDrawArrays(GL_TRIANGLES, 0, mesh.count);
        gl_->BindVertexArray(0);
    }

    void buildStatic(const TrackConfig& trackConfig, TrackId trackId) {
        Builder b;
        TrackWorldGenerator generator(b, trackConfig, trackId);
        generator.build();
        uploadStatic(b);
    }

    void setupSceneUniforms(V3 eye, const M4& lightVP, const M4& farLightVP, V3 lightDir,
                            bool useShadow, bool useFarShadow, bool directOutput) {
        gl_->UseProgram(program_);
        const V3 light = unit(lightDir);
        gl_->Uniform3f(uLight_, light.x, light.y, light.z);
        gl_->Uniform3f(uEye_, eye.x, eye.y, eye.z);
        gl_->Uniform3f(uFogColor_, skyHorizonColor_.x, skyHorizonColor_.y, skyHorizonColor_.z);
        gl_->Uniform3f(uSkyZenith_, skyZenithColor_.x, skyZenithColor_.y, skyZenithColor_.z);
        gl_->Uniform1f(uFogDensity_, 0.0010f);
        gl_->Uniform1i(uUnlit_, 0);
        gl_->Uniform1i(uTextMode_, 0);
        gl_->Uniform1i(uUseShadow_, useShadow ? 1 : 0);
        gl_->Uniform1i(uUseFarShadow_, useFarShadow ? 1 : 0);
        gl_->Uniform1i(uDirectOutput_, directOutput ? 1 : 0);
        gl_->Uniform1i(uNearPcfRadius_, qualitySettings_.nearPcfRadius);
        gl_->Uniform1i(uFarPcfRadius_, qualitySettings_.farPcfRadius);
        gl_->Uniform1f(uShadowTexel_, 1.0f / static_cast<float>(std::max(1, shadowSize_)));
        gl_->Uniform1f(uShadowFarTexel_, 1.0f / static_cast<float>(std::max(1, shadowSize_)));
        gl_->Uniform1f(uFarNormalOffset_, 0.035f);
        gl_->Uniform1f(uFarBias_, 0.0010f);
        gl_->Uniform1f(uFarSlopeBias_, 0.0030f);
        gl_->UniformMatrix4fv(uLightVP_, 1, GL_FALSE, lightVP.m);
        gl_->UniformMatrix4fv(uLightVPFar_, 1, GL_FALSE, farLightVP.m);
        gl_->Uniform1i(uShadowMap_, 0);
        gl_->Uniform1i(uFont_, 1);
        gl_->Uniform1i(uShadowMapFar_, 2);
    }

    void drawMesh(GLuint vao, const MeshInfo& mesh, const M4& model, const M4& vp, float alpha, bool unlit,
                  V3 contact={},float offset=0) {
        if (!mesh.count) return;
        gl_->BindVertexArray(vao);
        gl_->UseProgram(program_);
        const M4 mvp = vp * model;
        gl_->UniformMatrix4fv(uModel_, 1, GL_FALSE, model.m);
        gl_->UniformMatrix4fv(uMVP_, 1, GL_FALSE, mvp.m);
        gl_->Uniform3f(uContactNormal_,contact.x,contact.y,contact.z);
        gl_->Uniform1f(uContactOffset_,offset);
        gl_->Uniform1f(uAlpha_, alpha);
        gl_->Uniform1i(uUnlit_, unlit ? 1 : 0);
        gl_->Uniform1i(uTextMode_, 0);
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
        gl_->Uniform1i(uTextMode_, 0);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(builder.vertices.size()));
        gl_->BindVertexArray(0);
    }
    void drawBatchText(const std::vector<Vtx>& vertices, const M4& model, const M4& vp) {
        if (vertices.empty()) return;
        gl_->BindVertexArray(dynamicVao_);
        gl_->BindBuffer(GL_ARRAY_BUFFER, dynamicVbo_);
        gl_->BufferData(GL_ARRAY_BUFFER, static_cast<std::ptrdiff_t>(vertices.size() * sizeof(Vtx)),
                        vertices.data(), GL_DYNAMIC_DRAW);
        gl_->UseProgram(program_);
        const M4 mvp = vp * model;
        gl_->UniformMatrix4fv(uModel_, 1, GL_FALSE, model.m);
        gl_->UniformMatrix4fv(uMVP_, 1, GL_FALSE, mvp.m);
        gl_->Uniform1f(uAlpha_, 1.0f);
        gl_->Uniform1i(uUnlit_, 1);
        gl_->Uniform1i(uTextMode_, 1);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(vertices.size()));
        gl_->BindVertexArray(0);
    }
    void drawShadowBatch(const Builder& builder, const M4& model, const M4& lightVP) {
        if (builder.vertices.empty()) return;
        gl_->BindVertexArray(dynamicVao_);
        gl_->BindBuffer(GL_ARRAY_BUFFER, dynamicVbo_);
        gl_->BufferData(GL_ARRAY_BUFFER, static_cast<std::ptrdiff_t>(builder.vertices.size() * sizeof(Vtx)),
                        builder.vertices.data(), GL_DYNAMIC_DRAW);
        gl_->UseProgram(depthProgram_);
        const M4 mvp = lightVP * model;
        gl_->UniformMatrix4fv(depthMVP_, 1, GL_FALSE, mvp.m);
        gl_->Uniform3f(depthContactNormal_, 0.0f, 0.0f, 0.0f);
        gl_->Uniform1f(depthContactOffset_, 0.0f);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(builder.vertices.size()));
        gl_->BindVertexArray(0);
    }

    Camera makeCamera(const FrameState& frame, const CameraSettings& camera) {
        const V3 carPos{static_cast<float>(frame.vehicle.x), static_cast<float>(frame.vehicle.y), static_cast<float>(frame.vehicle.z)};
        const Quat& q = frame.vehicle.orientation;
        auto local = [&](Vec3 v) { return carPos + toV3(q.rotate(v)); };
        Camera result;
        if (camera.mode == 1) {
            // Front-quarter inspection view of the exposed drivetrain.
            result.eye = local({4.6, -2.0, 1.35});
            result.target = local({-0.25, 0.0, -0.02});
            result.up = {0, 0, 1};
            result.fov = 0.92f;
            return result;
        }
        if (camera.mode == 2) {
            // Free orbit around the drivetrain; mouse adjusts yaw/pitch and
            // the wheel adjusts distance.
            const V3 target = carPos + V3{0, 0, 0.10f};
            const float cp = std::cos(camera.orbitPitch), sp = std::sin(camera.orbitPitch);
            const V3 offset{std::cos(camera.orbitYaw) * cp, std::sin(camera.orbitYaw) * cp, sp};
            result.eye = target + offset * camera.orbitDistance;
            result.target = target;
            result.up = {0, 0, 1};
            return result;
        }
        if (camera.mode == 3) {
            // Engine bay and gearbox inspection camera.
            const V3 target = local({-0.78, 0.0, -0.03});
            result.eye = local({-2.65, -1.75, 1.17});
            result.target = target;
            result.up = {0, 0, 1};
            result.fov = 0.84f;
            return result;
        }
        // Chase camera with gentle smoothing, framed close enough to read the
        // engine, exhaust, driveline and suspension while driving.
        const V3 desired = local({-5.4, 0.0, 1.85});
        const V3 lookTarget = local({0.75, 0.0, 0.30});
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
        const float z = static_cast<float>(frame.vehicle.z - config_.cgHeight) + 0.026f;
        const float yaw = static_cast<float>(frame.vehicle.yaw);
        const float c = std::cos(yaw), s = std::sin(yaw);
        const V3 n{0, 0, 1};
        const Color core{0.0f, 0.0f, 0.0f, 0.46f};
        const Color edge{0.0f, 0.0f, 0.0f, 0.0f};
        const int segments = 28;
        const float rx = 2.62f, ry = 1.30f;
        auto pt = [&](float radius, float a) {
            const float lx = rx * radius * std::cos(a), ly = ry * radius * std::sin(a);
            return V3{x + c * lx - s * ly, y + s * lx + c * ly, z};
        };
        for (int i = 0; i < segments; ++i) {
            const float a0 = 6.2831853f * i / segments, a1 = 6.2831853f * (i + 1) / segments;
            const V3 in0 = pt(0.58f, a0), in1 = pt(0.58f, a1);
            const V3 out0 = pt(1.0f, a0), out1 = pt(1.0f, a1);
            b.vertex({x, y, z}, n, core);
            b.vertex(in0, n, core);
            b.vertex(in1, n, core);
            b.vertex(in0, n, core);
            b.vertex(out0, n, edge);
            b.vertex(out1, n, edge);
            b.vertex(in0, n, core);
            b.vertex(out1, n, edge);
            b.vertex(in1, n, core);
        }
    }

    void buildGhost(const FrameState& frame, Builder& b) const {
        if (!ghostAvailable_ || !track_) return;
        const double lapTime = frame.telemetry.lapTime;
        if (lapTime > ghost_.lapTime + 1e-6 || ghost_.samples.empty()) return;
        const auto& samples = ghost_.samples;
        std::size_t index = 0;
        if (lapTime <= samples.front().lapTime) {
            index = 0;
        } else if (lapTime >= samples.back().lapTime) {
            index = samples.size() - 1;
        } else {
            const auto it = std::upper_bound(samples.begin(), samples.end(), lapTime,
                [](double value, const GhostSample& sample) { return value < sample.lapTime; });
            index = std::max<std::size_t>(0, static_cast<std::size_t>(it - samples.begin()) - 1);
        }
        const auto& a = samples[index];
        const auto& next = samples[std::min(index + 1, samples.size() - 1)];
        double fraction = 0.0;
        if (next.lapTime > a.lapTime + 1e-9)
            fraction = std::clamp((lapTime - a.lapTime) / (next.lapTime - a.lapTime), 0.0, 1.0);
        // Samples are interpolated only inside the current stored segment.
        double x = a.x, y = a.y;
        double yaw = a.yaw;
        if (index + 1 < samples.size() && next.lapTime > a.lapTime + 1e-9) {
            x = a.x + fraction * (next.x - a.x);
            y = a.y + fraction * (next.y - a.y);
            double yawDelta = next.yaw - a.yaw;
            while (yawDelta > pi) yawDelta -= cycle;
            while (yawDelta < -pi) yawDelta += cycle;
            yaw += fraction * yawDelta;
        }
        const double ground = track_->surface(x, y).height;
        const Color ghostColor = material(0.12f, 0.62f, 0.76f, 0.32f, 0.15f, 0.42f);
        const float yawF = static_cast<float>(yaw);
        const float cx = std::cos(yawF), sx = std::sin(yawF);
        auto world = [&](float lx, float ly, float lz) {
            return V3{static_cast<float>(x) + cx * lx - sx * ly,
                      static_cast<float>(y) + sx * lx + cx * ly,
                      static_cast<float>(ground) + lz};
        };
        const M4 rotation = M4::rotZ(yawF);
        // Exposed-frame silhouette: rails, bulkheads, engine mass and four wheels.
        b.box(world(0.0f, 0.0f, 0.34f), {1.95f, 0.68f, 0.035f}, ghostColor, rotation);
        b.box(world(1.25f, 0.0f, 0.52f), {0.32f, 0.62f, 0.20f}, ghostColor, rotation);
        b.box(world(-0.78f, 0.0f, 0.55f), {0.38f, 0.42f, 0.24f}, ghostColor, rotation);
        for (float side : {-0.62f, 0.62f}) {
            b.cylinder(world(-1.88f, side, 0.50f), world(1.72f, side, 0.50f), 0.045f, 0.045f, 6, ghostColor, false);
            b.cylinder(world(-0.55f, side, 0.50f), world(-0.55f, side, 0.85f), 0.04f, 0.04f, 6, ghostColor, false);
        }
        const float axles[2]{static_cast<float>(config_.cgToFront), -static_cast<float>(config_.cgToRear)};
        for (float axle : axles) {
            for (float side : {-1.0f, 1.0f}) {
                const float wheelY = side * static_cast<float>(0.5 * config_.trackWidth);
                const float radius = static_cast<float>(config_.tire.radius);
                const float inner = wheelY - side * 0.10f;
                const float outer = wheelY + side * 0.10f;
                const bool front = axle > 0.0f;
                const float steer = front ? static_cast<float>(frame.vehicle.steerAngle) : 0.0f;
                const float sC = std::cos(steer), sS = std::sin(steer);
                const V3 w0 = world(axle - sS * inner, inner * sC, radius * 0.45f);
                const V3 w1 = world(axle - sS * outer, outer * sC, radius * 0.45f);
                b.cylinder(w0, w1, radius * 0.94f, radius * 0.94f, 12, ghostColor, true);
            }
        }
    }

    void ensureCarStaticMeshes(const VisualEngineInfo& info) {
        if (carStaticBuilt_ || !info.valid || info.count <= 0) return;
        Builder carOpaque, carTransparent, wheel, tireMesh, caliper;
        buildStaticCarParts(info, carOpaque, carTransparent, wheel, tireMesh, caliper);
        carStaticMesh_ = uploadMesh(carStaticVao_, carStaticVbo_, carOpaque);
        carStaticTransMesh_ = uploadMesh(carStaticTransVao_, carStaticTransVbo_, carTransparent);
        wheelMesh_ = uploadMesh(wheelVao_, wheelVbo_, wheel);
        tireMesh_ = uploadMesh(tireVao_, tireVbo_, tireMesh);
        caliperMesh_ = uploadMesh(caliperVao_, caliperVbo_, caliper);
        carStaticBuilt_ = true;
    }

    V3 engineMount(const VisualEngineInfo& info) const {
        float rearStation=0;
        for (int i=0;i<info.count;++i) rearStation=std::min(rearStation,static_cast<float>(info.station[i]));
        return {-static_cast<float>(config_.cgToRear)+0.30f-rearStation,0,-0.08f};
    }
    V3 axleDifferential(int axle) const {
        return {static_cast<float>(axle==0?config_.cgToFront:-config_.cgToRear),0,-0.12f};
    }
    float pivotY() const { return static_cast<float>(config_.trackWidth)*0.29f; }

    void buildStaticCarParts(const VisualEngineInfo& info, Builder& carOpaque, Builder& carTransparent,
                             Builder& wheel, Builder& tireMesh, Builder& caliper) {
        (void)carTransparent;
        const float radius = static_cast<float>(config_.tire.radius);
        const float width = 0.27f;
        const V3 engineOrigin=engineMount(info);
        // A connected space frame uses the same nodes for each extrusion and its
        // adjoining members. All coordinates are in chassis-local metres.
        {
            const float f=static_cast<float>(config_.cgToFront), r=-static_cast<float>(config_.cgToRear);
            const float p=pivotY(), sill=static_cast<float>(config_.trackWidth)*0.39f;
            const Color alloy=material(0.46f,0.51f,0.56f,0.34f,0.90f,1.0f,0.18f);
            const Color cast=material(0.30f,0.33f,0.36f,0.43f,0.84f);
            const Color floor=material(0.20f,0.23f,0.26f,0.52f,0.72f);
            const Color bolt=material(0.16f,0.18f,0.20f,0.26f,0.94f);
            float forwardStation=0;
            for(int i=0;i<info.count;++i) forwardStation=std::max(forwardStation,static_cast<float>(info.station[i]));
            const float firewall=std::max(r+0.93f,engineOrigin.x+forwardStation+0.37f), toe=f-0.60f;
            const float sillZ=-0.26f, cradleZ=-0.235f;
            const auto beam=[&](V3 a,V3 b,float w,float h,Color color) {
                carOpaque.beam(a,b,w,h,std::min(w,h)*0.12f,color);
            };
            const auto crossbar=[&](V3 node,float w,float h,Color color) {
                beam({node.x,-node.y,node.z},node,w,h,color);
            };
            for(float sign:{-1.f,1.f}) {
                const float y=sign*sill, inner=sign*p;
                const V3 frontSill{toe,y,sillZ}, rearSill{firewall,y,sillZ};
                const V3 frontRoof{toe-0.23f,y,0.28f}, rearRoof{firewall-0.04f,y,0.34f};
                beam(rearSill,frontSill,0.13f,0.16f,alloy);
                beam(frontSill,frontRoof,0.080f,0.080f,alloy);
                beam(rearSill,rearRoof,0.080f,0.080f,alloy);
                beam(frontRoof,rearRoof,0.060f,0.060f,alloy);
                // Short corner braces meet the side members rather than filling
                // the open door aperture with a full-width diagonal.
                const V3 frontBrace=frontSill+(frontRoof-frontSill)*0.28f;
                const V3 rearBrace=rearSill+(rearRoof-rearSill)*0.28f;
                beam(frontBrace,frontSill+(rearSill-frontSill)*0.16f,0.042f,0.044f,cast);
                beam(rearBrace,rearSill+(frontSill-rearSill)*0.16f,0.042f,0.044f,cast);
                for(float axle:{f,r}) {
                    const bool front=axle==f;
                    const float direction=front?1.f:-1.f;
                    const V3 sillNode=front?frontSill:rearSill;
                    const V3 lowerIn{axle-direction*0.20f,inner,cradleZ};
                    const V3 lowerOut{axle+direction*0.20f,inner,cradleZ};
                    const V3 upperIn{axle-direction*0.16f,inner,-0.04f};
                    const V3 upperOut{axle+direction*0.16f,inner,-0.04f};
                    const V3 top{axle,inner,0.115f};
                    const V3 bumper{axle+direction*(front?0.80f:0.83f),inner,cradleZ};
                    beam(sillNode,lowerIn,0.085f,0.100f,alloy);
                    beam(lowerIn,lowerOut,0.090f,0.090f,cast);
                    beam(lowerOut,bumper,0.080f,0.080f,alloy);
                    beam(upperIn,upperOut,0.070f,0.070f,cast);
                    beam(lowerIn,upperIn,0.065f,0.065f,cast);
                    beam(lowerOut,upperOut,0.065f,0.065f,cast);
                    beam(upperIn,top,0.060f,0.060f,cast);
                    beam(upperOut,top,0.060f,0.060f,cast);
                    // The damper tower is braced back to the connected sill.
                    beam(top,sillNode,0.055f,0.055f,alloy);
                    carOpaque.cylinder(top-V3{0,0,0.020f},top+V3{0,0,0.018f},0.055f,0.045f,20,cast);
                    for(V3 pickup:{lowerIn,lowerOut,upperIn,upperOut}) {
                        // Clevis ears straddle the inboard suspension pivot.
                        for(float dx:{-0.026f,0.026f}) {
                            V3 ear=pickup+V3{dx,0,0};
                            carOpaque.box(ear+V3{0,sign*0.019f,0},{0.006f,0.026f,0.028f},cast);
                        }
                        carOpaque.cylinder(pickup-V3{0.036f,0,0},pickup+V3{0.036f,0,0},0.010f,0.010f,12,bolt);
                    }
                }
                // Longitudinal floor members meet both cabin bulkheads.
                beam({firewall,sign*sill*0.43f,sillZ},{toe,sign*sill*0.43f,sillZ},0.055f,0.055f,alloy);
                carOpaque.box({(firewall+toe)*0.5f,y*0.70f,-0.331f},
                              {(toe-firewall)*0.5f,sill*0.28f,0.010f},floor);
            }
            // Cross-members terminate at the exact side-frame nodes.
            crossbar({toe,sill,sillZ},0.075f,0.085f,alloy);
            crossbar({firewall,sill,sillZ},0.075f,0.085f,alloy);
            crossbar({toe-0.23f,sill,0.28f},0.060f,0.060f,alloy);
            crossbar({firewall-0.04f,sill,0.34f},0.060f,0.060f,alloy);
            crossbar({(firewall+toe)*0.5f,sill,sillZ},0.055f,0.055f,alloy);
            for(float axle:{f,r}) {
                const float direction=axle==f?1.f:-1.f;
                for(float dx:{-0.20f,0.20f})
                    crossbar({axle+dx,p,cradleZ},0.080f,0.080f,alloy);
                crossbar({axle+direction*(axle==f?0.80f:0.83f),p,cradleZ},0.080f,0.080f,alloy);
            }
            // The documented three front heat exchangers fill the otherwise open crash bay.
            // Their coolant circuit is a packaging model; the engine's wall heat model is independent.
            const Color core=material(0.10f,0.12f,0.13f,0.75f,0.48f);
            const Color fin=material(0.28f,0.31f,0.33f,0.54f,0.68f);
            const Color hose=material(0.025f,0.028f,0.032f,0.87f,0.0f);
            const auto radiator=[&](float x,float y,float halfWidth,float bottom,float top) {
                const float h=(top-bottom)*0.5f, z=(top+bottom)*0.5f;
                carOpaque.box({x,y,z},{0.035f,halfWidth,h},core);
                for(float side:{-1.f,1.f}) {
                    carOpaque.beam({x,y+side*halfWidth,bottom},{x,y+side*halfWidth,top},0.065f,0.028f,0.004f,alloy);
                    carOpaque.beam({x,y-halfWidth,z+side*h},{x,y+halfWidth,z+side*h},0.028f,0.033f,0.004f,alloy);
                    carOpaque.cylinder({x+0.018f,y+side*halfWidth,bottom+0.025f},
                                       {x+0.042f,y+side*halfWidth,bottom+0.025f},0.010f,0.010f,12,cast);
                }
                for(int row=1;row<20;++row) {
                    const float fz=bottom+(top-bottom)*row/20.f;
                    carOpaque.box({x+0.037f,y,fz},{0.003f,halfWidth-0.018f,0.0016f},fin);
                }
                carOpaque.beam({x,y-halfWidth*0.72f,bottom},{x,y-halfWidth*0.72f,cradleZ},0.030f,0.030f,0.006f,cast);
                carOpaque.beam({x,y+halfWidth*0.72f,bottom},{x,y+halfWidth*0.72f,cradleZ},0.030f,0.030f,0.006f,cast);
            };
            for(float x:{f+0.39f,f+0.52f})
                crossbar({x,std::max(p,0.50f),cradleZ},0.055f,0.065f,alloy);
            radiator(f+0.52f,0,0.21f,-0.20f,0.015f);
            for(float sign:{-1.f,1.f}) {
                radiator(f+0.39f,sign*0.40f,0.145f,-0.19f,0.095f);
                const V3 sidePort{f+0.355f,sign*0.30f,-0.135f};
                const V3 centrePort{f+0.485f,sign*0.17f,-0.155f};
                for(V3 port:{sidePort,centrePort})
                    carOpaque.cylinder(port,port-V3{0.035f,0,0},0.021f,0.020f,16,cast);
                const V3 junction{f+0.18f,sign*0.31f,-0.18f};
                carOpaque.smoothTube({sidePort,{f+0.28f,sign*0.30f,-0.15f},junction},0.016f,hose,16);
                carOpaque.smoothTube({centrePort,{f+0.34f,sign*0.18f,-0.19f},junction},0.014f,hose,16);
                carOpaque.cylinder(junction+V3{0.035f,0,0},junction-V3{0.035f,0,0},0.022f,0.022f,16,cast);
                carOpaque.smoothTube({junction,{f-0.10f,sign*0.35f,-0.19f},
                    {toe,sign*0.35f,-0.20f},{firewall,sign*0.35f,-0.20f},
                    {engineOrigin.x+forwardStation+0.12f,sign*0.16f,engineOrigin.z-0.015f}},0.018f,hose,16);
                for(float x:{toe,firewall})
                    carOpaque.beam({x,sign*0.35f,-0.20f},{x,sign*0.35f,sillZ},0.025f,0.025f,0.004f,cast);
                // Engine and gearbox mounts land on the connected rear cradle.
                const float mountX=std::clamp(engineOrigin.x+0.09f,r+0.20f,firewall);
                const float mountT=(mountX-(r+0.20f))/(firewall-(r+0.20f));
                const float mountY=sign*std::lerp(p,sill,mountT);
                const float mountZ=std::lerp(cradleZ,sillZ,mountT);
                carOpaque.beam({mountX,sign*0.095f,engineOrigin.z-0.07f},
                    {mountX,mountY,mountZ},0.047f,0.044f,0.008f,cast);
                carOpaque.cylinder({mountX,sign*0.095f,engineOrigin.z-0.10f},
                    {mountX,sign*0.095f,engineOrigin.z-0.055f},0.034f,0.029f,16,hose);
                carOpaque.beam({r-0.20f,sign*0.13f,cradleZ},{r-0.20f,sign*p,cradleZ},
                               0.045f,0.045f,0.008f,cast);
                carOpaque.cylinder({r-0.20f,sign*0.13f,cradleZ},{r-0.20f,sign*0.13f,-0.17f},0.038f,0.032f,16,hose);
            }

        }
        if (info.count > 0) {
            const float bore = static_cast<float>(info.bore > 0.0 ? info.bore : 0.0845);
            const bool inlineLayout = std::abs(info.bankAngle) < 1e-6;
            float minStation = 0.0f, maxStation = 0.0f;
            for (int i = 0; i < info.count && i < 16; ++i) {
                if (i == 0) minStation = maxStation = static_cast<float>(info.station[i]);
                else {
                    minStation = std::min(minStation, static_cast<float>(info.station[i]));
                    maxStation = std::max(maxStation, static_cast<float>(info.station[i]));
                }
            }
            const float inlineLength = maxStation - minStation + 0.16f;
            const float deck=static_cast<float>(info.rod+0.5*info.stroke)+0.028f;
            const Color cast=material(0.40f,0.44f,0.48f,0.40f,0.86f);
            const Color machined=material(0.62f,0.66f,0.70f,0.22f,0.94f,1.0f,0.22f);
            const Color gasket=material(0.075f,0.08f,0.085f,0.64f,0.12f);
            const float x0=engineOrigin.x+minStation-0.045f, x1=engineOrigin.x+maxStation+0.045f;
            carOpaque.beam({x0,0,engineOrigin.z-0.073f},{x1,0,engineOrigin.z-0.073f},0.14f,0.056f,0.012f,cast);
            // Bank-specific longitudinal castings and open cylinder windows.
            // Retain a clear view of the existing moving crank, pistons and valves.
            for(int bank=0;bank<2;++bank) {
                int first=-1,last=-1;
                for(int i=0;i<info.count;++i) {
                    if((inlineLayout && bank==0)||(!inlineLayout && info.cylinderBank[i]==bank)) {
                        if(first<0||info.station[i]<info.station[first]) first=i;
                        if(last<0||info.station[i]>info.station[last]) last=i;
                    }
                }
                if(first<0) continue;
                const float rot=static_cast<float>(info.bankAngleCyl[first]);
                const V3 axis{0,std::sin(rot),std::cos(rot)}, side{0,std::cos(rot),-std::sin(rot)};
                const V3 start{engineOrigin.x+static_cast<float>(info.station[first])-bore*0.52f,0,engineOrigin.z};
                const V3 end{engineOrigin.x+static_cast<float>(info.station[last])+bore*0.52f,0,engineOrigin.z};
                for(float sign:{-1.f,1.f}) {
                    const V3 root=axis*0.055f+side*(sign*bore*0.51f);
                    carOpaque.beam(start+root,end+root,0.044f,0.043f,0.007f,cast);
                    const V3 headRail=axis*(deck+0.026f)+side*(sign*bore*0.62f);
                    carOpaque.beam(start+headRail,end+headRail,0.027f,0.032f,0.006f,cast);
                }
            }
            for(int i=0;i<info.count;++i) {
                const float rot=static_cast<float>(info.bankAngleCyl[i]);
                const V3 axis{0,std::sin(rot),std::cos(rot)}, side{0,std::cos(rot),-std::sin(rot)};
                const V3 base{engineOrigin.x+static_cast<float>(info.station[i]),0,engineOrigin.z};
                const M4 bank=M4::rotX(-rot);
                carOpaque.box(base+axis*(deck+0.020f),{bore*0.50f,bore*0.68f,0.016f},cast,bank);
                carOpaque.box(base+axis*(deck+0.002f),{bore*0.50f,bore*0.67f,0.003f},gasket,bank);
                for(float sign:{-1.f,1.f}) {
                    const V3 edge=base+side*(sign*bore*0.59f);
                    carOpaque.beam(edge+axis*0.055f,edge+axis*(deck-0.008f),0.022f,0.022f,0.005f,cast);
                    carOpaque.cylinder(edge+axis*(deck+0.030f),edge+axis*(deck+0.044f),0.008f,0.008f,8,machined);
                }
                carOpaque.cylinder(base+axis*(deck-0.045f),base+axis*(deck-0.004f),bore*0.53f,bore*0.53f,28,machined,false);
            }
            const Color intakeMetal = material(0.48f, 0.53f, 0.59f, 0.26f, 0.92f, 1.0f, 0.28f);
            const Color exhaustMetal = material(0.50f,0.36f,0.22f,0.32f,0.90f,1.0f,0.12f);
            const Color exhaustHeat = material(0.40f,0.35f,0.29f,0.40f,0.85f);
            const Color chrome = material(0.78f, 0.82f, 0.86f, 0.12f, 0.98f, 1.0f, 0.35f);
            const Color dark = material(0.050f, 0.058f, 0.072f, 0.42f, 0.58f);
            const bool opposed=std::abs(info.bankAngle)>150.0;
            const float plenumZ=engineOrigin.z+(opposed?0.23f:deck+0.12f);
            const float lengthX=std::max(0.24f,inlineLength);
            for(int plenum=0;plenum<info.intakePlenums;++plenum) {
                const float y=info.intakePlenums==1?0.f:(plenum==0?-0.051f:0.051f);
                const float width=info.intakePlenums==1?0.18f:0.086f;
                carOpaque.beam({engineOrigin.x-lengthX*0.5f,y,plenumZ},
                               {engineOrigin.x+lengthX*0.5f,y,plenumZ},width,0.070f,0.016f,dark);
            }
            const float intakeRadius=static_cast<float>(info.intakeDiameter*0.5+0.0015);
            const float headerRadius=static_cast<float>(info.exhaustDiameter*0.5+0.0015);
            const float throatRadius=static_cast<float>(info.throttleDiameter*0.5+0.0025);
            const float airboxRadius=static_cast<float>(info.airboxDiameter*0.5+0.0015);
            for(int branch=0;branch<info.intakeBranches;++branch) {
                const float sign=info.intakeBranches==1?1.f:(branch==0?-1.f:1.f);
                const V3 throttle{engineOrigin.x+lengthX*0.5f,info.intakeBranches==1?0.f:sign*0.055f,plenumZ};
                carOpaque.cylinder(throttle,throttle+V3{0.055f,0,0},throatRadius,throatRadius,24,intakeMetal,false);
                const V3 boxPort{engineOrigin.x+lengthX*0.5f+0.14f,sign*0.26f,plenumZ-0.07f};
                carOpaque.smoothTube({throttle+V3{0.055f,0,0},throttle+V3{0.12f,sign*0.045f,0.015f},boxPort},airboxRadius,dark);
                carOpaque.beam(boxPort,boxPort+V3{0,sign*0.18f,0},0.19f,0.10f,0.020f,dark);
                carOpaque.beam(boxPort+V3{0,sign*0.13f,-0.05f},
                    {boxPort.x,sign*pivotY(),-0.23f},0.025f,0.025f,0.005f,intakeMetal);
            }
            // Intake and exhaust ports derive their direction from the local
            // head plane. On a boxer the exhaust exits downwards, on a V engine
            // it exits out and down, and on an inline engine it exits sideways.
            struct PrimaryPort { V3 position, direction; };
            std::array<std::vector<PrimaryPort>,2> exhaustPorts;
            headerClearance=std::numeric_limits<double>::infinity();
            headerBendRadius=std::numeric_limits<double>::infinity();
            visualCollectorCount=visualPrimaryCount=0;
            for (int i=0;i<info.count;++i) {
                const float rot=static_cast<float>(info.bankAngleCyl[i]);
                const int bank=info.cylinderBank[i];
                const float sign=bank==0?-1.f:1.f;
                const V3 axis{0,std::sin(rot),std::cos(rot)};
                const V3 outward{0,sign*std::cos(rot),-sign*std::sin(rot)};
                const V3 base{engineOrigin.x+static_cast<float>(info.station[i]),0,engineOrigin.z};
                const V3 head=base+axis*(deck+0.022f);
                const V3 intake=head-outward*(bore*0.65f);
                const V3 intakeEnd{base.x,sign*(info.intakePlenums==1?0.065f:0.051f),plenumZ};
                carOpaque.cylinder(intake+outward*0.006f,intake-outward*0.012f,
                                   intakeRadius+0.006f,intakeRadius+0.004f,20,intakeMetal);
                carOpaque.smoothTube({intake,intake-outward*0.045f,intakeEnd},intakeRadius,intakeMetal,20);
                const V3 port=head+outward*(bore*0.68f);
                carOpaque.cylinder(port-outward*0.009f,port+outward*0.012f,
                                   headerRadius+0.010f,headerRadius+0.010f,24,exhaustMetal);
                for(float dx:{-1.f,1.f}) {
                    const V3 bolt=port+V3{dx*(headerRadius+0.014f),0,0}-outward*0.005f;
                    carOpaque.cylinder(bolt,bolt+outward*0.018f,0.007f,0.007f,10,machined);
                }
                exhaustPorts[bank].push_back({port,outward});
            }
            const float rear=-static_cast<float>(config_.cgToRear);
            const float end=rear-0.88f;
            const float tailRadius=static_cast<float>(info.tailDiameter*0.5+0.0015);
            const float mufflerRadius=static_cast<float>(info.mufflerDiameter*0.5+0.003);
            // Each active group receives its own non-overlapping primary
            // lanes, a broad collector inlet and one continuous tail route.
            std::array<V3,2> rearTail{};
            std::array<bool,2> active{};
            for(int bank=0;bank<2;++bank) {
                auto& ports=exhaustPorts[bank];
                if(ports.empty()) continue;
                active[bank]=true;
                ++visualCollectorCount;
                visualPrimaryCount+=static_cast<int>(ports.size());
                const float sign=bank==0?-1.f:1.f;
                std::sort(ports.begin(),ports.end(),[](const auto& a,const auto& b) {
                    return a.position.x<b.position.x;
                });
                const float lanePitch=2.f*headerRadius+0.012f;
                const bool vLayout=!inlineLayout && !opposed;
                // The V-engine primaries descend ahead of the rear damper
                // tower, and the parallel runs fit inside the inboard pickups.
                const float laneOffset=vLayout?0.010f:std::abs(ports.front().direction.y)*0.055f;
                const float sideStart=std::max(std::abs(ports.front().position.y)+laneOffset,0.12f);
                const float laneZ=inlineLayout?0.05f:std::max(-0.24f,ports.front().position.z+
                    (vLayout?-0.135f:ports.front().direction.z*0.08f));
                const float inletX=ports.front().position.x-0.27f;
                const float halfSpread=0.5f*lanePitch*static_cast<float>(ports.size()-1);
                const V3 collectorIn{inletX,sign*(sideStart+halfSpread),laneZ};
                std::vector<std::vector<V3>> routes;
                for(std::size_t j=0;j<ports.size();++j) {
                    const auto& port=ports[j];
                    const float laneY=sign*(sideStart+j*lanePitch);
                    const V3 a=port.position;
                    const V3 b=a+port.direction*(opposed?0.10f:(vLayout?0.065f:0.08f));
                    const V3 d{std::max(inletX+0.020f,a.x-0.18f-0.12f*std::abs(laneY-a.y)),laneY,laneZ};
                    const V3 c=d+V3{opposed?0.09f:0.105f,0,0};
                    std::vector<V3> curve;
                    constexpr int samples=64;
                    for(int i=0;i<=samples;++i) {
                        const float t=static_cast<float>(i)/samples,u=1.f-t;
                        curve.push_back(a*(u*u*u)+b*(3*u*u*t)+c*(3*u*t*t)+d*(t*t*t));
                        const V3 tangent=(b-a)*(3*u*u)+(c-b)*(6*u*t)+(d-c)*(3*t*t);
                        const V3 second=(c-b*2.f+a)*(6*u)+(d-c*2.f+b)*(6*t);
                        const float k=length(cross(tangent,second));
                        if(k>1e-8f) {
                            const double speed=length(tangent);
                            headerBendRadius=std::min(headerBendRadius,speed*speed*speed/k);
                        }
                    }
                    const V3 finish{inletX-0.004f,laneY,laneZ};
                    const int straightSamples=std::max(1,static_cast<int>(std::ceil(length(finish-d)/0.003f)));
                    for(int i=1;i<=straightSamples;++i)
                        curve.push_back(d+(finish-d)*(static_cast<float>(i)/straightSamples));
                    carOpaque.sweepTube(curve,headerRadius,exhaustMetal,24);
                    for(const auto& other:routes)
                        for(std::size_t k=1;k<curve.size();++k)
                            for(std::size_t m=1;m<other.size();++m)
                                headerClearance=std::min(headerClearance,static_cast<double>(
                                    segmentDistance(curve[k-1],curve[k],other[m-1],other[m])-2*headerRadius));
                    routes.push_back(std::move(curve));
                }
                const float inletRadius=headerRadius+0.006f;
                // The expanding inlet follows the group width. Its length
                // reflects the configured volume, within packaging bounds.
                const float inletArea=static_cast<float>(pi)*inletRadius*inletRadius+
                                       4.f*inletRadius*halfSpread;
                const float outletArea=static_cast<float>(pi)*tailRadius*tailRadius;
                const float collectorLength=std::clamp(static_cast<float>(info.collectorVolume)/
                    ((inletArea+outletArea)*0.5f),0.12f,0.23f);
                carOpaque.headerCollector(collectorIn,static_cast<int>(ports.size()),lanePitch,headerRadius,
                                          inletRadius,collectorLength,tailRadius,exhaustMetal);
                const V3 collectorOut=collectorIn-V3{collectorLength,0,0};
                // Reserve room for the transition from the collector. Long
                // custom mufflers use the available visual space; zero length
                // denotes an uninterrupted tail pipe.
                const float mufflerLength=std::clamp(static_cast<float>(info.mufflerLength),
                    0.f,std::max(0.f,collectorOut.x-end-0.14f));
                const float start=end+mufflerLength;
                const V3 p3{start,sign*0.27f,-0.19f};
                const V3 p1=collectorOut+V3{-0.05f,0,0};
                const V3 p2{std::lerp(p1.x,p3.x,0.65f),sign*0.30f,-0.20f};
                carOpaque.smoothTube({collectorOut,p1,p2,p3},tailRadius,exhaustMetal,24);
                rearTail[bank]=p2;
                const V3 resonatorEnd=p2+unit(V3{-0.70f,-sign*0.55f,0.45f})*static_cast<float>(info.resonatorLength);
                const float branchRadius=static_cast<float>(info.resonatorDiameter*0.5+0.0015);
                carOpaque.cylinder(p2,resonatorEnd,branchRadius,branchRadius,14,exhaustHeat);
                if(mufflerLength>0.001f) {
                    const float taper=std::min(0.018f,mufflerLength*0.2f);
                    carOpaque.cylinder(p3+V3{taper,0,0},p3-V3{taper,0,0},
                                       tailRadius,mufflerRadius,28,exhaustHeat);
                    carOpaque.cylinder(p3-V3{taper,0,0},{end+taper,sign*0.27f,-0.19f},
                                       mufflerRadius,mufflerRadius,32,exhaustHeat);
                    carOpaque.cylinder({end+taper,sign*0.27f,-0.19f},{end,sign*0.27f,-0.19f},
                                       mufflerRadius,mufflerRadius*0.65f,28,exhaustHeat);
                    const float inset=std::min(0.04f,mufflerLength*0.25f);
                    for(float x:{start-inset,end+inset}) {
                        const float strap=std::min(0.008f,mufflerLength*0.1f);
                        carOpaque.cylinder({x-strap,sign*0.27f,-0.19f},{x+strap,sign*0.27f,-0.19f},
                                           mufflerRadius+0.002f,mufflerRadius+0.002f,28,intakeMetal,false);
                        carOpaque.beam({x,sign*(0.27f+mufflerRadius),-0.19f},{x,sign*0.45f,-0.23f},
                                       0.023f,0.022f,0.004f,intakeMetal);
                    }
                }
                // Two visual outlets per collector preserve the combined tail flow area.
                const float tipRadius=static_cast<float>(info.tailDiameter*0.5/std::sqrt(2.0))+0.0015f;
                for(float dy:{-tipRadius,tipRadius}) {
                    const V3 mouth{end-0.15f,sign*0.27f+dy,-0.19f};
                    const V3 stem{end,sign*0.27f+dy,-0.19f};
                    carOpaque.cylinder(stem,mouth,tipRadius,tipRadius,24,chrome,false);
                    carOpaque.cylinder(mouth,mouth-V3{0.005f,0,0},tipRadius,tipRadius-0.003f,24,chrome,false);
                    carOpaque.cylinder(mouth-V3{0.005f,0,0},mouth+V3{0.07f,0,0},tipRadius-0.003f,tipRadius-0.004f,24,dark,false);
                }
            }
            if(!std::isfinite(headerClearance)) headerClearance=0;
            if(!std::isfinite(headerBendRadius)) headerBendRadius=0;
            if(info.crossover>0 && active[0] && active[1]) {
                const float rad=static_cast<float>(info.crossoverDiameter*0.5+0.0015);
                if(info.crossover<1.5) {
                    carOpaque.cylinder(rearTail[0],rearTail[1],rad,rad,20,exhaustMetal);
                } else {
                    const V3 middle=(rearTail[0]+rearTail[1])*0.5f;
                    for(int bank=0;bank<2;++bank)
                        carOpaque.smoothTube({rearTail[bank]+V3{0.04f,0,0},middle,
                                              rearTail[1-bank]-V3{0.04f,0,0}},rad,exhaustMetal,20);
                }
            }
        }
        // Rear transaxle, front final drive and forward shaft, with cast ribs and flange joints.
        {
            const Color cast=material(0.35f,0.39f,0.43f,0.40f,0.84f);
            const Color steel=material(0.25f,0.28f,0.32f,0.24f,0.94f);
            const V3 rear=axleDifferential(1), front=axleDifferential(0);
            const V3 bell=rear+V3{0.20f,0,0.04f};
            carOpaque.cylinder(bell+V3{0.060f,0,0},bell-V3{0.09f,0,0},0.142f,0.105f,36,cast,false);
            carOpaque.cylinder(bell+V3{0.060f,0,0},bell+V3{0.045f,0,0},0.148f,0.148f,36,steel,false);
            carOpaque.beam(rear+V3{-0.25f,0,0.035f},rear+V3{0.12f,0,0.035f},0.25f,0.23f,0.035f,cast);
            carOpaque.beam(rear+V3{-0.37f,0,0.035f},rear+V3{-0.25f,0,0.035f},0.20f,0.18f,0.033f,cast);
            carOpaque.beam(rear+V3{-0.257f,0,0.035f},rear+V3{-0.243f,0,0.035f},0.257f,0.237f,0.035f,steel);
            for(int k=0;k<5;++k) {
                const float x=rear.x-0.22f+0.071f*k;
                carOpaque.beam({x,-0.097f,rear.z+0.147f},{x,0.097f,rear.z+0.147f},
                               0.013f,0.016f,0.003f,cast);
                for(float sign:{-1.f,1.f})
                    carOpaque.beam({x,sign*0.103f,rear.z+0.147f},{x,sign*0.130f,rear.z+0.043f},
                                   0.012f,0.015f,0.003f,cast);
            }
            for(int k=0;k<8;++k) {
                const float theta=static_cast<float>(2*pi*k/8);
                const V3 bolt=bell+V3{0.062f,0.133f*std::cos(theta),0.133f*std::sin(theta)};
                carOpaque.cylinder(bolt,bolt+V3{0.009f,0,0},0.008f,0.008f,6,steel);
            }
            for(int axle=0;axle<2;++axle) {
                if((axle==0&&info.layout==DriveLayout::rearWheelDrive)||
                   (axle==1&&info.layout==DriveLayout::frontWheelDrive)) continue;
                const V3 diff=axle==0?front:rear;
                carOpaque.cylinder(diff-V3{0,0.12f,0},diff+V3{0,0.12f,0},0.092f,0.092f,20,cast);
                for(float sign:{-1.f,1.f}) {
                    carOpaque.cylinder(diff+V3{0,sign*0.10f,0},diff+V3{0,sign*0.16f,0},0.055f,0.040f,16,steel);
                }
            }
            carOpaque.beam(front-V3{0.15f,0,0},front+V3{0.11f,0,0},0.13f,0.15f,0.025f,cast);
            carOpaque.cylinder(front+V3{0.12f,-0.34f,-0.04f},front+V3{0.12f,0.34f,-0.04f},0.026f,0.026f,16,steel);
            carOpaque.cylinder(rear+V3{-0.11f,-0.34f,-0.04f},rear+V3{-0.11f,0.34f,-0.04f},0.018f,0.018f,14,cast);
            const V3 a=rear+V3{0.08f,0.16f,-0.08f}, b{rear.x+0.88f,0.16f,-0.20f},
                     c{rear.x+1.12f,0,-0.20f}, d=front+V3{-0.10f,0,-0.04f};
            if(info.layout!=DriveLayout::rearWheelDrive) {
                for(auto pair:{std::pair{a,b},std::pair{b,c},std::pair{c,d}})
                    carOpaque.cylinder(pair.first,pair.second,0.025f,0.025f,16,steel);
                for(V3 joint:{a,b,c,d}) carOpaque.sphere(joint,0.036f,cast,12,7);
            }
        }
        // --- Cached wheel and brake-caliper local meshes (axis = local Y) ---
        {
            const Color tire = material(0.018f, 0.020f, 0.023f, 0.94f, 0.0f);
            const Color rim = material(0.66f, 0.70f, 0.76f, 0.18f, 0.96f, 1.0f, 0.25f);
            const Color rimDark = material(0.080f, 0.095f, 0.115f, 0.36f, 0.78f);
            const Color disc = material(0.52f, 0.56f, 0.61f, 0.24f, 0.96f, 1.0f, 0.10f);
            const Color caliperColor = material(0.78f, 0.035f, 0.025f, 0.24f, 0.35f, 1.0f, 0.85f);
            const Color hubNut = material(0.74f, 0.76f, 0.80f, 0.18f, 0.96f, 1.0f, 0.20f);
            const std::vector<std::pair<float,float>> tireProfile={
                {radius*0.70f,-width*0.43f},{radius*0.82f,-width*0.48f},{radius*0.91f,-width*0.50f},
                {radius*0.965f,-width*0.46f},{radius*0.99f,-width*0.37f},{radius,-width*0.29f},
                {radius,-width*0.23f},{radius-0.0035f,-width*0.21f},{radius-0.0035f,-width*0.18f},{radius,-width*0.16f},
                {radius,-width*0.045f},{radius-0.0035f,-width*0.025f},{radius-0.0035f,width*0.025f},{radius,width*0.045f},
                {radius,width*0.16f},{radius-0.0035f,width*0.18f},{radius-0.0035f,width*0.21f},{radius,width*0.23f},
                {radius,width*0.29f},{radius*0.99f,width*0.37f},{radius*0.965f,width*0.46f},
                {radius*0.91f,width*0.50f},{radius*0.82f,width*0.48f},{radius*0.70f,width*0.43f}};
            // One continuous tread surface: slots are actual shallow radial recesses.
            constexpr int sections=168;
            const auto tireVertex=[&](std::size_t row,int segment) {
                const auto [r,y]=tireProfile[row];
                const float angle=6.283185307f*segment/sections;
                const float axial=std::abs(y)/width;
                const float shoulder=std::clamp((axial-0.21f)*25,0.f,1.f)*std::clamp((0.42f-axial)*20,0.f,1.f);
                const float phase=segment/4.f-axial*1.9f;
                const float groove=std::max(0.f,1.f-std::abs(phase-std::round(phase))*4.f);
                const float rr=r-0.003f*shoulder*groove;
                return V3{rr*std::cos(angle),y,rr*std::sin(angle)};
            };
            const auto tireNormal=[&](std::size_t row,int segment) {
                const V3 across=tireVertex(std::min(row+1,tireProfile.size()-1),segment)
                    -tireVertex(row?row-1:row,segment);
                const V3 around=tireVertex(row,segment+1)-tireVertex(row,segment-1);
                return unit(cross(across,around));
            };
            for(std::size_t row=0;row+1<tireProfile.size();++row) for(int j=0;j<sections;++j) {
                const auto v=[&](std::size_t r,int q) {
                    tireMesh.vertex(tireVertex(r,q),tireNormal(r,q),tire);
                };
                v(row,j); v(row+1,j); v(row+1,j+1); v(row,j); v(row+1,j+1); v(row,j+1);
            }
            const std::vector<std::pair<float, float>> rimProfile = {
                {radius * 0.62f, -width * 0.43f}, {radius * 0.71f, -width * 0.48f},
                {radius * 0.71f, width * 0.48f}, {radius * 0.62f, width * 0.43f},
            };
            wheel.revolveY(rimProfile, 64, rim);
            wheel.cylinder({0, -width * 0.34f, 0}, {0, width * 0.34f, 0}, radius * 0.63f, radius * 0.63f, 30, rimDark, false);
            for (float faceSign : {-1.0f, 1.0f}) {
                const std::vector<std::pair<float, float>> faceProfile = {
                    {radius * 0.61f, faceSign * width * 0.43f}, {radius * 0.71f, faceSign * width * 0.48f},
                    {radius * 0.58f, faceSign * width * 0.48f}, {radius * 0.55f, faceSign * width * 0.41f},
                };
                std::vector<std::pair<float, float>> face = faceProfile;
                if (faceSign < 0.0f) std::reverse(face.begin(), face.end());
                wheel.revolveY(face, 64, rim);
                for (int spoke = 0; spoke < 5; ++spoke) {
                    const float baseAngle = 6.2831853f * spoke / 5.0f;
                    for (float offset : {-0.115f, 0.115f}) {
                        const float a = baseAngle + offset;
                        const V3 spokeCenter{std::sin(a) * radius * 0.34f, faceSign * width * 0.425f,
                                             std::cos(a) * radius * 0.34f};
                        const V3 d{std::sin(a),0,std::cos(a)};
                        wheel.beam(spokeCenter-d*radius*0.24f,spokeCenter+d*radius*0.32f,0.033f,0.028f,0.006f,rim);
                    }
                }
                wheel.cylinder({0, faceSign * width * 0.39f, 0}, {0, faceSign * width * 0.46f, 0},
                               radius * 0.19f, radius * 0.16f, 24, rimDark);
                wheel.cylinder({0, faceSign * width * 0.46f, 0}, {0, faceSign * width * 0.50f, 0},
                               radius * 0.09f, radius * 0.07f, 20, hubNut);
                for (int lug = 0; lug < 5; ++lug) {
                    const float a = 6.2831853f * lug / 5.0f;
                    const V3 lugCenter{std::sin(a) * radius * 0.135f, faceSign * width * 0.475f,
                                       std::cos(a) * radius * 0.135f};
                    wheel.sphere(lugCenter, 0.011f, hubNut, 8, 5);
                }
            }
            for(float center:{-0.012f,0.012f}) {
                wheel.revolveY({{radius*0.22f,center-0.004f},{radius*0.55f,center-0.004f},
                    {radius*0.55f,center+0.004f},{radius*0.22f,center+0.004f}},64,disc);
            }
            wheel.cylinder({0,-0.024f,0},{0,0.024f,0},radius*0.24f,radius*0.24f,32,rimDark);
            for(int j=0;j<20;++j) {
                const float a=6.283185307f*j/20;
                const V3 d{std::cos(a),0,std::sin(a)};
                wheel.beam(d*radius*0.39f,d*radius*0.54f,0.010f,0.016f,0.002f,disc);
            }
            caliper.beam({-radius*0.29f,0,radius*0.45f},{radius*0.08f,0,radius*0.45f},0.088f,0.062f,0.012f,caliperColor);
            for(float sign:{-1.f,1.f}) {
                caliper.beam({-radius*0.29f,sign*0.045f,radius*0.40f},{radius*0.08f,sign*0.045f,radius*0.40f},
                             0.030f,0.078f,0.008f,caliperColor);
                for(float x:{-radius*0.22f,-radius*0.04f})
                    caliper.cylinder({x,sign*0.045f,radius*0.40f},{x,sign*0.064f,radius*0.40f},0.025f,0.022f,12,caliperColor);
            }
        }
    }

    void buildCarDynamic(const FrameState& frame, const M4& carPose, Builder& carOpaque, Builder& carTransparent,
                         Builder& worldOpaque, Builder& worldTransparent) {
        (void)carPose;
        (void)worldOpaque;
        (void)worldTransparent;
        const VehicleState& vehicle = frame.vehicle;
        const VehicleConfig& cfg = config_;
        const double engineAngle = frame.engine.angle;
        const double camIntake = frame.engine.intakeCamOffset;
        const double camExhaust = frame.engine.exhaustCamOffset;
        const auto& info = frame.visual;
        const V3 engineOrigin=engineMount(info);

        const Quat inverse = vehicle.orientation.conjugate();
        const Vec3 carPos{vehicle.x, vehicle.y, vehicle.z};
        std::array<Vec3, 4> wheelCenterWorld{};
        wheelCenterError=wheelSteerError=wheelCamberError=0;
        for (int i = 0; i < 4; ++i) {
            const auto index = static_cast<std::size_t>(i);
            const double lx = i < 2 ? cfg.cgToFront : -cfg.cgToRear;
            const double ly = (i == frontLeft || i == rearLeft) ? 0.5 * cfg.trackWidth : -0.5 * cfg.trackWidth;
            const Vec3 corner{lx, ly, 0.0};
            const Vec3 mountWorld = carPos + vehicle.orientation.rotate(corner);
            wheelCenterWorld[index] = {mountWorld.x, mountWorld.y, vehicle.wheelHeight[index]};
            const V3 center = toV3(wheelCenterWorld[index]);
            const Vec3 surfaceNormal=normalized(Vec3{frame.surface.normalX,frame.surface.normalY,frame.surface.normalZ});
            const Vec3 forward=vehicle.orientation.rotate({1,0,0});
            const Vec3 tangent=normalized(forward-surfaceNormal*dot(forward,surfaceNormal));
            const Vec3 heading=Quat::fromAxisAngle(surfaceNormal,vehicle.wheelSteerAngle[index]).rotate(tangent);
            const Vec3 lateral=normalized(cross(surfaceNormal,heading));
            const double camber=vehicle.camber[index];
            const V3 x=toV3(heading), y=toV3(lateral*std::cos(camber)-surfaceNormal*std::sin(camber)),
                     z=toV3(surfaceNormal*std::cos(camber)+lateral*std::sin(camber));
            M4 upright=M4::translation(center);
            for(int col=0;col<3;++col) {
                const V3 axis=col==0?x:col==1?y:z;
                upright.m[col*4]=axis.x; upright.m[col*4+1]=axis.y; upright.m[col*4+2]=axis.z;
            }
            frameUprightTransforms_[index]=upright;
            const V3 measured=transformPoint(upright,{0,0,0});
            wheelCenterError=std::max(wheelCenterError,length(Vec3{measured.x,measured.y,measured.z}-wheelCenterWorld[index]));
            const V3 actualHeading=transformVector(upright,{1,0,0}), actualUp=transformVector(upright,{0,0,1});
            const double realizedSteer=std::atan2(dot(actualHeading,toV3(cross(surfaceNormal,tangent))),dot(actualHeading,toV3(tangent)));
            const double realizedCamber=std::asin(std::clamp(static_cast<double>(dot(actualUp,toV3(lateral))),-1.0,1.0));
            wheelSteerError=std::max(wheelSteerError,std::abs(realizedSteer-vehicle.wheelSteerAngle[index]));
            wheelCamberError=std::max(wheelCamberError,std::abs(realizedCamber-camber));
            const float tireWidth=i<2?0.235f:0.295f;
            const M4 spin=upright*M4::rotY(static_cast<float>(visualWheelAngle_[index]))*M4::scale({1,tireWidth/0.27f,1});
            frameWheelTransforms_[index]=spin;
            const V3 n=toV3(surfaceNormal);
            contactNormal_[index]={dot(transformVector(spin,{1,0,0}),n),
                dot(transformVector(spin,{0,1,0}),n),dot(transformVector(spin,{0,0,1}),n)};
            contactOffset_[index]=dot(n,center-V3{static_cast<float>(vehicle.x),static_cast<float>(vehicle.y),
                                    static_cast<float>(frame.surface.height)});
        }

        // --- Moving engine internals ---
        const float crankRadius = static_cast<float>(info.stroke * 0.5);
        if (info.valid && info.count > 0) {
            const float bore = static_cast<float>(info.bore > 0.0 ? info.bore : 0.0845);
            float minStation = 0.0f, maxStation = 0.0f;
            for (int i = 0; i < info.count && i < 16; ++i) {
                if (i == 0) minStation = maxStation = static_cast<float>(info.station[i]);
                else {
                    minStation = std::min(minStation, static_cast<float>(info.station[i]));
                    maxStation = std::max(maxStation, static_cast<float>(info.station[i]));
                }
            }
            const float rodF = static_cast<float>(info.rod);
            const float deck=rodF+crankRadius+0.028f;
            const Color alloy = material(0.56f, 0.61f, 0.68f, 0.22f, 0.94f, 1.0f, 0.22f);
            const Color steel = material(0.35f, 0.39f, 0.44f, 0.30f, 0.90f);
            const Color dark = material(0.050f, 0.058f, 0.072f, 0.42f, 0.58f);
            const Color bronze = material(0.58f, 0.32f, 0.12f, 0.28f, 0.90f, 1.0f, 0.15f);
            const Color pistonColor = material(0.76f, 0.80f, 0.86f, 0.16f, 0.96f, 1.0f, 0.25f);
            const Color red = material(0.72f, 0.035f, 0.025f, 0.26f, 0.32f, 1.0f, 0.75f);
            const Color shaftMetal = material(0.38f, 0.42f, 0.48f, 0.26f, 0.92f);
            const Color cvBoot = material(0.040f, 0.044f, 0.052f, 0.78f, 0.0f);
            const float crankX0 = engineOrigin.x + minStation - 0.063f;
            const float crankX1 = engineOrigin.x + maxStation + 0.063f;
            carOpaque.cylinder({crankX0, engineOrigin.y, engineOrigin.z}, {crankX1, engineOrigin.y, engineOrigin.z},
                               0.028f, 0.028f, 14, steel);
            const M4 crankRot = M4::rotX(static_cast<float>(engineAngle));
            for (int i = 0; i < info.count && i < 16; ++i) {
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
                carOpaque.cylinder(pin - axis * 0.020f, pin + axis * 0.030f, bore * 0.46f, bore * 0.46f, 14, pistonColor);
                for(float dx:{-0.020f,0.020f}) {
                    carOpaque.beam(base+V3{dx,0,0},crankPin+V3{dx,0,0},0.034f,0.017f,0.004f,steel);
                }
                carOpaque.beam(crankPin,pin,0.018f,0.014f,0.003f,alloy);
                carOpaque.cylinder(pin-V3{0.018f,0,0},pin+V3{0.018f,0,0},0.010f,0.010f,10,steel);
                for(float height:{0.013f,0.021f})
                    carOpaque.cylinder(pin+axis*height,pin+axis*(height+0.0025f),bore*0.471f,bore*0.471f,14,dark,false);
                carOpaque.cylinder(crankPin - V3{0.012f, 0, 0}, crankPin + V3{0.012f, 0, 0}, 0.020f, 0.020f, 12, steel);
                const V3 camBase = base + axis * (deck+0.064f);
                for (int cam = -1; cam <= 1; cam += 2) {
                    const auto& timing = cam < 0 ? info.intake : info.exhaust;
                    const double offsetAngle = cam < 0 ? camIntake : camExhaust;
                    const V3 camLine = camBase + side * (static_cast<float>(cam) * bore * 0.25f);
                    const float camPhase = static_cast<float>(0.5 * (local - offsetAngle
                        - (timing.open + timing.close) * 0.5 * degrees));
                    const V3 lobeOffset = axis * (0.006f * std::cos(camPhase)) + side * (0.006f * std::sin(camPhase));
                    carOpaque.cylinder(camLine - V3{0.044f, 0, 0} + lobeOffset,
                                       camLine + V3{0.044f, 0, 0} + lobeOffset, 0.011f, 0.011f, 10, bronze);
                    const double lift = valveLift(timing,local-offsetAngle);
                    for (int v = 0; v < 2; ++v) {
                        const float sideSign = v == 0 ? -1.0f : 1.0f;
                        const V3 stem = base+V3{sideSign*bore*0.22f,0,0}+axis*(deck-static_cast<float>(lift))
                            +side*(static_cast<float>(cam)*bore*0.25f);
                        carOpaque.cylinder(stem,stem+axis*0.058f,0.0035f,0.0035f,5,steel);
                        carOpaque.cylinder(stem-axis*0.002f,stem+axis*0.002f,
                                           static_cast<float>(timing.diameter) * 0.5f,
                                           static_cast<float>(timing.diameter) * 0.5f, 8,
                                           cam < 0 ? alloy : bronze);
                    }
                }
            }
            // Flywheel and clutch at the rear crank flange. Transmission internals remain inside the casting.
            const V3 rearDiff=axleDifferential(1), frontDiff=axleDifferential(0);
            const V3 fly{crankX0-0.02f,0,engineOrigin.z};
            carOpaque.cylinder(fly-V3{0.022f,0,0},fly+V3{0.018f,0,0},0.108f,0.108f,24,steel);
            carOpaque.cylinder(fly-V3{0.026f,0,0},fly-V3{0.021f,0,0},0.078f,0.078f,20,bronze);
            carOpaque.box(fly,{0.030f,0.082f,0.008f},dark,crankRot);
            const float angle=static_cast<float>((visualWheelAngle_[0]+visualWheelAngle_[1])*0.5*info.finalDrive);
            const V3 mark{0,0.0255f*std::cos(angle),0.0255f*std::sin(angle)};
            if(info.layout!=DriveLayout::rearWheelDrive)
                carOpaque.cylinder({rearDiff.x+1.15f,mark.y,-0.20f+mark.z},
                                   {frontDiff.x-0.15f,mark.y,-0.16f+mark.z},0.0024f,0.0024f,6,bronze,false);
            const auto uprightPoint=[&](std::size_t i,V3 p) {
                const V3 world=transformPoint(frameUprightTransforms_[i],p);
                return toV3(inverse.rotate(Vec3{world.x,world.y,world.z}-carPos));
            };
            for(int i=0;i<4;++i) {
                if((i<2&&info.layout==DriveLayout::rearWheelDrive)||(i>=2&&info.layout==DriveLayout::frontWheelDrive)) continue;
                const auto index=static_cast<std::size_t>(i);
                const float sign=(i==frontLeft||i==rearLeft)?1.f:-1.f;
                const V3 diff=i<2?frontDiff:rearDiff;
                const V3 inner=diff+V3{0,sign*0.16f,0};
                const V3 hub=uprightPoint(index,{0,-sign*(i<2?0.103f:0.128f),0});
                const V3 axis=unit(hub-inner);
                carOpaque.cylinder(inner,hub,0.022f,0.022f,12,shaftMetal);
                for(int end=0;end<2;++end) {
                    const V3 joint=end?hub:inner;
                    carOpaque.sphere(joint,0.036f,cvBoot,12,6);
                    for(float d:{0.018f,0.028f,0.038f}) {
                        const V3 towards=end?-axis:axis;
                        carOpaque.cylinder(joint+towards*d,joint+towards*(d+0.005f),0.031f-d*0.22f,0.031f-d*0.22f,10,cvBoot,false);
                    }
                }
                const V3 radial=unit(cross(axis,V3{0,0,1}));
                const V3 crossRadial=cross(axis,radial);
                const float theta=static_cast<float>(visualWheelAngle_[index]);
                const V3 mark=(radial*std::cos(theta)+crossRadial*std::sin(theta))*0.023f;
                carOpaque.cylinder(inner+axis*0.10f+mark,hub-axis*0.10f+mark,0.0025f,0.0025f,5,bronze,false);
            }
        }
        // --- Moving suspension arms, springs, dampers and steering links ---
        {
            const Color armColor = material(0.13f, 0.16f, 0.20f, 0.32f, 0.78f);
            const Color springColor = material(0.92f, 0.52f, 0.03f, 0.24f, 0.35f, 1.0f, 0.75f);
            const Color damperColor = material(0.42f, 0.46f, 0.52f, 0.20f, 0.94f, 1.0f, 0.25f);
            const Color jointColor = material(0.56f, 0.38f, 0.12f, 0.28f, 0.90f);
            for (int i = 0; i < 4; ++i) {
                const auto index = static_cast<std::size_t>(i);
                const double side = (i == frontLeft || i == rearLeft) ? 1.0 : -1.0;
                const float sign=static_cast<float>(side);
                const float axle=static_cast<float>(i<2?cfg.cgToFront:-cfg.cgToRear);
                const auto uprightPoint=[&](V3 p) {
                    const V3 world=transformPoint(frameUprightTransforms_[index],p);
                    return toV3(inverse.rotate(Vec3{world.x,world.y,world.z}-carPos));
                };
                const float inboard=i<2?0.100f:0.125f;
                const V3 lowerOuter=uprightPoint({0,-sign*inboard,-0.105f});
                const V3 upperOuter=uprightPoint({0,-sign*inboard,0.105f});
                const float innerY=sign*pivotY();
                const V3 lowerFront{axle+0.20f,innerY,-0.235f}, lowerRear{axle-0.20f,innerY,-0.235f};
                const V3 upperFront{axle+0.16f,innerY,-0.04f}, upperRear{axle-0.16f,innerY,-0.04f};
                carOpaque.beam(lowerFront,lowerOuter,0.045f,0.027f,0.007f,armColor);
                carOpaque.beam(lowerRear,lowerOuter,0.045f,0.027f,0.007f,armColor);
                carOpaque.beam(upperFront,upperOuter,0.034f,0.024f,0.006f,armColor);
                carOpaque.beam(upperRear,upperOuter,0.034f,0.024f,0.006f,armColor);
                for(V3 joint:{lowerFront,lowerRear,upperFront,upperRear})
                    carOpaque.cylinder(joint-V3{0.025f,0,0},joint+V3{0.025f,0,0},0.022f,0.022f,10,jointColor);
                carOpaque.beam(lowerOuter,upperOuter,0.044f,0.046f,0.010f,damperColor);
                carOpaque.sphere(lowerOuter,0.026f,jointColor,10,5);
                carOpaque.sphere(upperOuter,0.026f,jointColor,10,5);
                const V3 lowerMount=lowerOuter*0.76f+(lowerFront+lowerRear)*0.12f;
                const V3 topMount{axle,innerY,0.115f};
                const V3 damper=topMount-lowerMount;
                const V3 bottomSeat=lowerMount+damper*0.14f, topSeat=topMount-damper*0.10f;
                carOpaque.cylinder(lowerMount,lowerMount+damper*0.58f,0.027f,0.027f,12,damperColor);
                carOpaque.cylinder(lowerMount+damper*0.50f,topMount,0.012f,0.012f,10,jointColor);
                carOpaque.cylinder(bottomSeat,bottomSeat+damper*0.035f,0.052f,0.052f,16,damperColor);
                carOpaque.cylinder(topSeat-damper*0.035f,topSeat,0.052f,0.052f,16,damperColor);
                carOpaque.helix(bottomSeat,topSeat,0.044f,6.0f,springColor,0.0075f,40);
                const V3 rack{axle+(i<2?0.12f:-0.11f),sign*0.34f,-0.16f};
                const V3 tie=uprightPoint({i<2?0.075f:-0.075f,-sign*inboard,-0.025f});
                carOpaque.cylinder(rack,tie,0.012f,0.012f,10,armColor);
                carOpaque.sphere(tie,0.019f,jointColor,9,5);
            }
        }
        (void)carTransparent;
    }

    void prepareMinimap(const MinimapPanelLayout& layout) {
        minimap_.prepare(layout);
        if (minimap_.revision() == hudMapRevision_) return;
        const auto& vertices = minimap_.staticVertices();
        if (!hudMapVao_) {
            gl_->GenVertexArrays(1, &hudMapVao_);
            gl_->GenBuffers(1, &hudMapVbo_);
            configureVao(hudMapVao_, hudMapVbo_);
        }
        if (!vertices.empty()) {
            gl_->BindBuffer(GL_ARRAY_BUFFER, hudMapVbo_);
            gl_->BufferData(GL_ARRAY_BUFFER, static_cast<std::ptrdiff_t>(vertices.size() * sizeof(Vtx)),
                            vertices.data(), GL_STATIC_DRAW);
            gl_->BindBuffer(GL_ARRAY_BUFFER, 0);
        }
        hudMapMesh_.count = static_cast<GLsizei>(vertices.size());
        hudMapRevision_ = minimap_.revision();
    }

    void drawDynoChart(const FrameState& frame, Builder& b) {
        const float width = static_cast<float>(width_);
        const float height = static_cast<float>(height_);
        constexpr float sidebarWidth = 342.0f;
        const float sx = width - sidebarWidth;
        const auto minimapLayout = minimapPanelLayout(width, height, !minimap_.empty());
        const bool minimapDrawn = minimapLayout.visible;
        const float panelH = std::clamp(height * 0.36f, 236.0f, 360.0f);
        const float panelY = height - panelH - 16.0f;
        float panelX = minimapDrawn ? minimapLayout.x + minimapLayout.w + 16.0f : 18.0f;
        // At short window heights the chart's top edge overlaps the stacked
        // left selector column; keep the same 16 px clearance used by the
        // gauge cluster so the new ASSISTS button never overlaps the chart.
        if (panelY < assistButtonY + assistButtonHeight + 8.0f)
            panelX = std::max(panelX, assistButtonX + assistButtonWidth + 16.0f);
        const float panelRight = sx - 16.0f;
        const float panelW = panelRight - panelX;
        if (panelW < 320.0f || height < 480.0f) return;
        const Color panel{0.028f, 0.040f, 0.054f, 0.90f};
        const Color edge = rgba(0.22f, 0.31f, 0.38f, 0.9f);
        const Color white{0.91f, 0.95f, 0.98f, 1.0f};
        const Color muted{0.58f, 0.66f, 0.73f, 1.0f};
        const Color accent{0.34f, 0.88f, 0.80f, 1.0f};
        const Color amber{0.97f, 0.67f, 0.36f, 1.0f};
        const Color torqueColor{1.0f, 0.63f, 0.22f, 1.0f};
        const Color powerColor{0.30f, 0.82f, 1.0f, 1.0f};
        const Color gridColor = rgba(0.34f, 0.44f, 0.52f, 0.32f);
        const Color axisColor = rgba(0.42f, 0.53f, 0.62f, 0.68f);
        const Color plotBack = rgba(0.012f, 0.020f, 0.028f, 0.78f);
        addRect(b, panelX, panelY, panelW, panelH, panel);
        addRect(b, panelX, panelY, panelW, 1.0f, edge);

        const DynoView& view = dynoView_;
        constexpr float pad = 14.0f;
        const float headerX = panelX + pad;
        const float headerRight = panelX + panelW - pad;
        const float row1Y = panelY + 9.0f;
        addText(b, fontInfo_, headerX, row1Y, 1.55f, "DYNO  FULL-LOAD", white);
        if (!view.engineLabel.empty()) {
            const float titleCursor = headerX + textWidth(fontInfo_, "DYNO  FULL-LOAD", 1.55f) + 10.0f;
            addText(b, fontInfo_, titleCursor, row1Y + 1.0f, 1.45f, "/ " + view.engineLabel, accent);
        }
        std::string status;
        Color statusColor = muted;
        if (view.error) { status = "CURVE UNAVAILABLE"; statusColor = amber; }
        else if (view.computing) { status = "COMPUTING " + fixed(view.progress * 100.0, 0) + "%"; statusColor = amber; }
        else if (view.complete) { status = "CURVE READY"; statusColor = accent; }
        else if (view.valid) { status = "QUEUED"; }
        else status = "--";
        constexpr float statusScale = 1.25f;
        addText(b, fontInfo_, headerRight - textWidth(fontInfo_, status, statusScale), row1Y + 2.0f,
                statusScale, status, statusColor);

        const bool compact = panelW < 660.0f;
        const float row2Y = panelY + 28.0f;
        float lx = headerX;
        constexpr float legendScale = 1.18f;
        addRect(b, lx, row2Y + 5.0f, 16.0f, 2.5f, torqueColor);
        lx += 21.0f;
        addText(b, fontInfo_, lx, row2Y, legendScale, "TORQUE Nm", muted);
        lx += textWidth(fontInfo_, "TORQUE Nm", legendScale) + 13.0f;
        addRect(b, lx, row2Y + 5.0f, 16.0f, 2.5f, powerColor);
        lx += 21.0f;
        addText(b, fontInfo_, lx, row2Y, legendScale, "POWER kW / hk (PS)", muted);
        lx += textWidth(fontInfo_, "POWER kW / hk (PS)", legendScale) + 13.0f;
        addDisc(b, lx + 5.0f, row2Y + 6.0f, 4.3f, white, 12);
        lx += 14.0f;
        addText(b, fontInfo_, lx, row2Y, legendScale, "CURRENT", muted);

        bool currentValid = false;
        double curRpm = 0.0, curTorqueNm = 0.0, curPowerW = 0.0;
        if (frame.ready) {
            const auto& op = frame.operating;
            const double cycleAge = frame.engine.time - op.cycleTime;
            if (op.cycleValid && cycleAge >= 0.0 && cycleAge < 0.6) {
                currentValid = true;
                curRpm = op.cycleRpm;
                curTorqueNm = op.cycleTorqueNm;
                curPowerW = op.cyclePowerW;
            } else if (op.instantaneousRpm > 1.0) {
                currentValid = true;
                curRpm = op.instantaneousRpm;
                curTorqueNm = op.instantaneousTorqueNm;
                curPowerW = op.instantaneousPowerW;
            }
        }
        const double curPowerKw = curPowerW / 1000.0;
        const std::string currentText = currentValid
            ? "NOW  " + fixed(curRpm) + " RPM   TQ " + fixed(curTorqueNm, 0) + " Nm   PWR "
              + fixed(curPowerKw, 0) + " kW / " + fixed(kilowattsToMetricHorsepower(curPowerKw), 0) + " hk"
            : std::string("NOW  --");
        constexpr float readoutScale = 1.2f;
        if (!compact) {
            addText(b, fontInfo_, headerRight - textWidth(fontInfo_, currentText, readoutScale),
                    row2Y + 1.0f, readoutScale, currentText, currentValid ? white : muted);
        } else {
            addText(b, fontInfo_, headerX, row2Y + 16.0f, readoutScale, currentText, currentValid ? white : muted);
        }

        const float plotTop = panelY + (compact ? 62.0f : 48.0f);
        const float plotBottom = panelY + panelH - 30.0f;
        const float plotLeft = panelX + 54.0f;
        const float plotRight = panelX + panelW - 86.0f;
        const float plotW = plotRight - plotLeft;
        const float plotH = plotBottom - plotTop;
        if (plotW < 80.0f || plotH < 40.0f) return;
        addRect(b, plotLeft, plotTop, plotW, plotH, plotBack);

        const double limitRpm = view.limitRpm > 100.0 ? view.limitRpm : 8250.0;
        const double axisMaxRpm = std::ceil(limitRpm / 1000.0) * 1000.0;
        double peakTorque = 0.0, peakPower = 0.0;
        for (const auto& point : view.points) {
            peakTorque = std::max(peakTorque, point.torqueNm);
            peakPower = std::max(peakPower, point.powerW);
        }
        if (currentValid) {
            peakTorque = std::max(peakTorque, curTorqueNm);
            peakPower = std::max(peakPower, curPowerW);
        }
        if (!(peakTorque > 1.0)) peakTorque = 100.0;
        if (!(peakPower > 1.0)) peakPower = 10000.0;
        const double torqueMax = niceAxisMaximum(peakTorque);
        const double powerMax = niceAxisMaximum(peakPower / 1000.0) * 1000.0;
        auto xForRpm = [&](double rpm) {
            return plotLeft + static_cast<float>(std::clamp(rpm / axisMaxRpm, 0.0, 1.0)) * plotW;
        };
        auto yForTorque = [&](double torque) {
            return plotBottom - static_cast<float>(std::clamp(torque / torqueMax, 0.0, 1.0)) * plotH;
        };
        auto yForPower = [&](double power) {
            return plotBottom - static_cast<float>(std::clamp(power / powerMax, 0.0, 1.0)) * plotH;
        };

        constexpr int horizontalDivisions = 4;
        for (int i = 0; i <= horizontalDivisions; ++i) {
            const float fraction = static_cast<float>(i) / static_cast<float>(horizontalDivisions);
            const float y = plotBottom - fraction * plotH;
            addRect(b, plotLeft, y - 0.5f, plotW, 1.0f, i == 0 ? axisColor : gridColor);
            const std::string torqueLabel = fixed(torqueMax * fraction, 0);
            addText(b, fontInfo_, plotLeft - 8.0f - textWidth(fontInfo_, torqueLabel, 1.12f),
                    y - 5.5f, 1.12f, torqueLabel, muted);
            const double kw = powerMax * static_cast<double>(fraction) / 1000.0;
            const std::string powerLabel = fixed(kw, 0) + " / " + fixed(kilowattsToMetricHorsepower(kw), 0);
            addText(b, fontInfo_, plotRight + 10.0f, y - 5.5f, 1.12f, powerLabel, white);
        }
        const int rpmTickStep = plotW < 420.0f ? 2000 : 1000;
        for (int rpm = 0; rpm <= static_cast<int>(axisMaxRpm + 0.5); rpm += rpmTickStep) {
            const float x = plotLeft + static_cast<float>(static_cast<double>(rpm) / axisMaxRpm) * plotW;
            addRect(b, x - 0.5f, plotTop, 1.0f, plotH, gridColor);
            const std::string label = std::to_string(rpm);
            const float labelW = textWidth(fontInfo_, label, 1.1f);
            const bool lastTick = rpm + rpmTickStep > static_cast<int>(axisMaxRpm + 0.5);
            const float labelX = lastTick ? x - labelW : x - labelW * 0.5f;
            addText(b, fontInfo_, labelX, plotBottom + 6.0f, 1.1f, label, muted);
        }
        addText(b, fontInfo_, plotLeft - 8.0f - textWidth(fontInfo_, "Nm", 1.1f), plotBottom + 6.0f,
                1.1f, "Nm", muted);
        addText(b, fontInfo_, plotRight + 15.0f, plotBottom + 6.0f, 1.1f, "kW / hk", muted);
        const std::string rpmTitle = "ENGINE RPM";
        addText(b, fontInfo_, plotLeft + (plotW - textWidth(fontInfo_, rpmTitle, 1.05f)) * 0.5f,
                plotBottom + 17.0f, 1.05f, rpmTitle, muted);

        // Limiter line and curves.
        if (limitRpm < axisMaxRpm - 1.0) {
            const float limitX = plotLeft + static_cast<float>(limitRpm / axisMaxRpm) * plotW;
            addDashedLine(b, limitX, plotTop, limitX, plotBottom, 1.1f, 4.0f, 3.0f,
                          rgba(1.0f, 0.32f, 0.25f, 0.38f));
        }
        if (currentValid) {
            const float needleX = xForRpm(curRpm);
            addDashedLine(b, needleX, plotTop, needleX, plotBottom, 1.2f, 4.0f, 3.0f,
                          rgba(0.92f, 0.97f, 1.0f, 0.55f));
        }
        std::vector<std::pair<float, float>> torqueLine, powerLine;
        torqueLine.reserve(view.points.size());
        powerLine.reserve(view.points.size());
        for (const auto& point : view.points) {
            torqueLine.emplace_back(xForRpm(point.rpm), yForTorque(point.torqueNm));
            powerLine.emplace_back(xForRpm(point.rpm), yForPower(point.powerW));
        }
        addPolyline(b, torqueLine, 2.6f, torqueColor);
        addPolyline(b, powerLine, 2.6f, powerColor);

        const DynoCurvePoint* maxTorque = nullptr;
        const DynoCurvePoint* maxPower = nullptr;
        for (const auto& point : view.points) {
            if (!maxTorque || point.torqueNm > maxTorque->torqueNm) maxTorque = &point;
            if (!maxPower || point.powerW > maxPower->powerW) maxPower = &point;
        }
        std::vector<std::array<float, 4>> placedLabels;
        auto drawPlotLabel = [&](float anchorX, float anchorY, Color color, const std::string& text,
                                 bool preferBelow) {
            constexpr float scale = 1.12f;
            constexpr float padBox = 4.0f;
            const float textW = textWidth(fontInfo_, text, scale);
            const float textH = scale * 11.0f;
            struct Candidate { float x, y; };
            const float aboveY = anchorY - textH - 9.0f;
            const float belowY = anchorY + 9.0f;
            const float minX = plotLeft + padBox + 3.0f;
            const float maxX = plotRight - textW - padBox - 3.0f;
            const float centerX = std::clamp(anchorX - textW * 0.25f, minX, std::max(minX, maxX));
            const Candidate candidates[] = {
                {centerX, preferBelow ? belowY : aboveY},
                {centerX, preferBelow ? aboveY : belowY},
                {minX, aboveY}, {std::max(minX, maxX), aboveY},
                {minX, belowY}, {std::max(minX, maxX), belowY},
                {std::clamp(anchorX + 11.0f, minX, std::max(minX, maxX)), anchorY - textH * 0.5f},
                {std::clamp(anchorX - textW - 11.0f, minX, std::max(minX, maxX)), anchorY - textH * 0.5f},
            };
            auto inside = [&](float x, float y) {
                return x - padBox >= plotLeft + 2.0f && x + textW + padBox <= plotRight - 2.0f
                    && y - padBox >= plotTop + 2.0f && y + textH + padBox <= plotBottom - 2.0f;
            };
            auto overlaps = [&](float x, float y) {
                const float bx = x - padBox, by = y - padBox, bw = textW + 2.0f * padBox, bh = textH + 2.0f * padBox;
                for (const auto& other : placedLabels)
                    if (!(bx + bw < other[0] || other[0] + other[2] < bx
                          || by + bh < other[1] || other[1] + other[3] < by)) return true;
                return false;
            };
            float chosenX = centerX, chosenY = preferBelow ? belowY : aboveY;
            bool found = false;
            for (const auto& candidate : candidates) {
                if (inside(candidate.x, candidate.y) && !overlaps(candidate.x, candidate.y)) {
                    chosenX = candidate.x; chosenY = candidate.y; found = true; break;
                }
            }
            if (!found) {
                for (const auto& candidate : candidates) {
                    if (inside(candidate.x, candidate.y)) {
                        chosenX = candidate.x; chosenY = candidate.y; found = true; break;
                    }
                }
            }
            if (!found) {
                chosenX = std::clamp(chosenX, plotLeft + padBox, std::max(plotLeft + padBox, plotRight - textW - padBox));
                chosenY = std::clamp(chosenY, plotTop + padBox, std::max(plotTop + padBox, plotBottom - textH - padBox));
            }
            placedLabels.push_back({chosenX - padBox, chosenY - padBox, textW + 2.0f * padBox, textH + 2.0f * padBox});
            addRect(b, chosenX - padBox, chosenY - padBox, textW + 2.0f * padBox, textH + 2.0f * padBox,
                    rgba(0.016f, 0.026f, 0.036f, 0.82f));
            addRect(b, chosenX - padBox, chosenY - padBox, 2.0f, textH + 2.0f * padBox, color);
            addText(b, fontInfo_, chosenX, chosenY, scale, text, color);
        };
        if (maxTorque) {
            const float mx = xForRpm(maxTorque->rpm), my = yForTorque(maxTorque->torqueNm);
            addDashedLine(b, mx, my, mx, plotBottom, 1.0f, 3.0f, 3.0f, withAlpha(torqueColor, 0.38f));
            addDiamond(b, mx, my, 6.8f, rgba(0.02f, 0.03f, 0.04f, 0.92f));
            addDiamond(b, mx, my, 4.9f, torqueColor);
            drawPlotLabel(mx, my, torqueColor,
                          "MAX TQ " + fixed(maxTorque->torqueNm, 0) + " Nm @ " + fixed(maxTorque->rpm, 0) + " RPM",
                          my < plotTop + plotH * 0.35f);
        }
        if (maxPower) {
            const float px = xForRpm(maxPower->rpm), py = yForPower(maxPower->powerW);
            addDashedLine(b, px, py, px, plotBottom, 1.0f, 3.0f, 3.0f, withAlpha(powerColor, 0.38f));
            addDiamond(b, px, py, 6.8f, rgba(0.02f, 0.03f, 0.04f, 0.92f));
            addDiamond(b, px, py, 4.9f, powerColor);
            drawPlotLabel(px, py, powerColor,
                          "MAX PWR " + fixed(maxPower->powerKw(), 0) + " kW / "
                              + fixed(maxPower->powerHk(), 0) + " hk @ " + fixed(maxPower->rpm, 0) + " RPM",
                          py < plotTop + plotH * 0.35f);
        }
        if (currentValid) {
            const float cx = xForRpm(curRpm);
            const float torqueY = yForTorque(curTorqueNm);
            const float powerY = yForPower(curPowerW);
            addDisc(b, cx, torqueY, 7.0f, rgba(0.02f, 0.03f, 0.04f, 0.92f), 18);
            addDisc(b, cx, torqueY, 4.4f, white, 16);
            addDisc(b, cx, powerY, 7.0f, rgba(0.02f, 0.03f, 0.04f, 0.92f), 18);
            addDisc(b, cx, powerY, 4.4f, white, 16);
        }
        if (view.points.empty()) {
            const std::string message = view.error ? "CURVE UNAVAILABLE"
                : view.computing ? "COMPUTING FULL-LOAD CURVE..." : "NO CURVE DATA";
            const float scale = 1.35f;
            addText(b, fontInfo_, plotLeft + (plotW - textWidth(fontInfo_, message, scale)) * 0.5f,
                    plotTop + plotH * 0.5f - 8.0f, scale, message, view.computing ? amber : muted);
        }
        if (view.computing) {
            addRect(b, panelX, panelY + panelH - 3.0f, panelW * static_cast<float>(std::clamp(view.progress, 0.0, 1.0)),
                    3.0f, amber);
        }
    }

    void drawGaugeCluster(const FrameState& frame, Builder& b) {
        const float width = static_cast<float>(width_);
        const float height = static_cast<float>(height_);
        const float sidebar = 342.0f;
        const float sx = width - sidebar;
        const float leftBound = 316.0f;
        const float availW = sx - 14.0f - leftBound;
        if (availW < 240.0f) return;
        constexpr float virtualW = 600.0f, virtualH = 210.0f;
        const float scale = std::min(1.25f, availW / virtualW);
        const float panelW = virtualW * scale;
        const float panelH = virtualH * scale;
        const float x0 = leftBound + (availW - panelW) * 0.5f;
        const float y0 = 10.0f;
        if (y0 + panelH > height - 8.0f) return;

        const Color panel{0.028f, 0.040f, 0.054f, 0.92f};
        const Color edge = rgba(0.22f, 0.31f, 0.38f, 0.9f);
        const Color white{0.91f, 0.95f, 0.98f, 1.0f};
        const Color muted{0.58f, 0.66f, 0.73f, 1.0f};
        const Color accent{0.34f, 0.88f, 0.80f, 1.0f};
        const Color amber{0.97f, 0.67f, 0.36f, 1.0f};
        const Color blue{0.43f, 0.67f, 0.96f, 1.0f};
        const Color speedColor{0.28f, 0.84f, 1.0f, 1.0f};
        const Color speedBright{0.68f, 0.95f, 1.0f, 1.0f};
        const Color rpmColor{1.0f, 0.63f, 0.22f, 1.0f};
        const Color redColor{1.0f, 0.26f, 0.20f, 1.0f};
        const Color barBack{0.11f, 0.16f, 0.21f, 1.0f};
        const Color stripBack = rgba(0.008f, 0.013f, 0.020f, 0.88f);

        auto px = [&](float lx) { return x0 + lx * scale; };
        auto py = [&](float ly) { return y0 + ly * scale; };
        auto rect = [&](float lx, float ly, float lw, float lh, Color c) {
            addRect(b, px(lx), py(ly), lw * scale, lh * scale, c);
        };
        auto text = [&](float lx, float ly, float size, const std::string& str, Color c, int align) {
            const float pixelSize = size * scale;
            const float w = textWidth(fontInfo_, str, pixelSize);
            float x = px(lx);
            if (align == 1) x -= w * 0.5f;
            else if (align == 2) x -= w;
            addText(b, fontInfo_, x, py(ly), pixelSize, str, c);
        };
        auto textAt = [&](float lx, float ly, float size, const std::string& str, Color c) {
            const float pixelSize = size * scale;
            const float w = textWidth(fontInfo_, str, pixelSize);
            const float h = pixelSize * 11.0f;
            addText(b, fontInfo_, px(lx) - w * 0.5f, py(ly) - h * 0.5f, pixelSize, str, c);
        };
        auto dialPoint = [](float lcx, float lcy, double fraction, float radius, float& ox, float& oy) {
            const float a = static_cast<float>(gaugeSweepStartDeg
                + std::clamp(fraction, 0.0, 1.0) * gaugeSweepDeg) * 0.017453292519943295f;
            ox = lcx + std::cos(a) * radius;
            oy = lcy + std::sin(a) * radius;
        };
        auto drawTick = [&](float lcx, float lcy, double fraction, float rInner, float rOuter,
                            float thickness, Color c) {
            const float a = static_cast<float>(gaugeSweepStartDeg + std::clamp(fraction, 0.0, 1.0) * gaugeSweepDeg)
                * 0.017453292519943295f;
            const float ca = std::cos(a), sa = std::sin(a);
            const float cx = px(lcx), cy = py(lcy);
            addLine(b, cx + ca * rInner * scale, cy + sa * rInner * scale,
                    cx + ca * rOuter * scale, cy + sa * rOuter * scale, std::max(1.0f, thickness * scale), c);
        };

        // Panel housing with accent corner rules.
        rect(0.0f, 0.0f, virtualW, virtualH, panel);
        rect(0.0f, 0.0f, virtualW, 1.0f, edge);
        rect(0.0f, virtualH - 1.0f, virtualW, 1.0f, rgba(0.14f, 0.20f, 0.26f, 0.85f));
        rect(0.0f, 0.0f, 34.0f, 2.0f, withAlpha(speedColor, 0.55f));
        rect(virtualW - 34.0f, 0.0f, 34.0f, 2.0f, withAlpha(redColor, 0.55f));

        const double limitRpm = frame.visual.limitRpm > 100.0 ? frame.visual.limitRpm : 8250.0;
        const double idleRpm = frame.visual.idleRpm > 0.0 ? frame.visual.idleRpm : 850.0;
        const double rpm = frame.telemetry.rpm;
        const double speedKmh = frame.telemetry.speedKmh;
        const double fullScaleRpm = tachometerFullScaleRpm(limitRpm);
        const bool warning = tachometerWarningActive(rpm, limitRpm);
        const bool limiterActive = frame.engine.limiter || rpm >= limitRpm;
        const double phase = std::fmod(std::max(0.0, frame.engine.time), 0.20);
        const bool blinkOn = phase < 0.10;

        // Integrated 26-segment shift-light strip driven by the configured limiter.
        constexpr int ledCount = 26;
        const float stripX = 22.0f, stripY = 9.0f, stripW = 556.0f, stripH = 9.0f, gap = 2.6f;
        const float ledW = (stripW - gap * (ledCount - 1)) / ledCount;
        rect(stripX - 5.0f, stripY - 3.0f, stripW + 10.0f, stripH + 6.0f, stripBack);
        const float lit = static_cast<float>(gaugeFraction(rpm, limitRpm)) * static_cast<float>(ledCount);
        for (int i = 0; i < ledCount; ++i) {
            const float lx = stripX + i * (ledW + gap);
            rect(lx, stripY, ledW, stripH, barBack);
            if (static_cast<float>(i) + 0.5f <= lit) {
                Color c = i < 15 ? Color{0.22f, 0.86f, 0.92f, 1.0f} : (i < 21 ? amber : redColor);
                if (warning && i >= 15 && !blinkOn) c = withAlpha(c, 0.38f);
                rect(lx, stripY, ledW, stripH, c);
            }
        }

        const float speedCx = 100.0f, speedCy = 118.0f;
        const float rpmCx = 500.0f, rpmCy = 118.0f;
        auto drawDialBase = [&](float lcx, float lcy) {
            const float cx = px(lcx), cy = py(lcy);
            const float r = 84.0f * scale;
            const float face = 78.0f * scale;
            addDisc(b, cx, cy, r + 1.5f * scale, rgba(0.0f, 0.0f, 0.0f, 0.35f), 48);
            addDisc(b, cx, cy, r, rgba(0.14f, 0.19f, 0.24f, 0.98f), 48);
            addArcBand(b, cx, cy, 79.5f * scale, 83.4f * scale, 202.0f, 338.0f,
                       rgba(0.46f, 0.57f, 0.65f, 0.34f), 22);
            addDisc(b, cx, cy, face, rgba(0.009f, 0.015f, 0.022f, 0.98f), 48);
            addDisc(b, cx, cy, face * 0.74f, rgba(0.024f, 0.037f, 0.050f, 0.34f), 40);
            addArcBand(b, cx, cy, 70.8f * scale, 77.0f * scale,
                       static_cast<float>(gaugeSweepStartDeg),
                       static_cast<float>(gaugeSweepStartDeg + gaugeSweepDeg),
                       rgba(0.18f, 0.26f, 0.32f, 0.70f), 46);
        };
        auto drawProgressArc = [&](float lcx, float lcy, double fraction, Color c, float rIn, float rOut) {
            if (!(fraction > 0.0)) return;
            const float clamped = static_cast<float>(std::clamp(fraction, 0.0, 1.0));
            const float end = static_cast<float>(gaugeSweepStartDeg) + clamped * static_cast<float>(gaugeSweepDeg);
            const int segments = std::max(2, static_cast<int>(std::ceil(clamped * 46.0f)));
            addArcBand(b, px(lcx), py(lcy), rIn * scale, rOut * scale,
                       static_cast<float>(gaugeSweepStartDeg), end, c, segments);
        };
        auto drawNeedle = [&](float lcx, float lcy, double angleDeg, Color color) {
            const float cx = px(lcx), cy = py(lcy);
            const float a = static_cast<float>(angleDeg);
            addGaugeNeedle(b, cx + 0.8f * scale, cy + 1.0f * scale, a, 12.0f * scale, 60.0f * scale,
                           3.0f * scale, rgba(0.0f, 0.0f, 0.0f, 0.48f));
            addGaugeNeedle(b, cx, cy, a, 12.0f * scale, 60.0f * scale, 2.15f * scale, color);
            addDisc(b, cx, cy, 7.0f * scale, rgba(0.020f, 0.030f, 0.040f, 0.98f), 20);
            addDisc(b, cx, cy, 4.4f * scale, withAlpha(color, 0.95f), 16);
            addDisc(b, cx, cy, 1.9f * scale, rgba(0.020f, 0.030f, 0.040f, 0.92f), 12);
        };

        // Speedometer: cyan/white motorsport dial with 0-320 km/h sweep.
        drawDialBase(speedCx, speedCy);
        drawProgressArc(speedCx, speedCy, speedometerFraction(speedKmh), speedColor, 71.6f, 76.2f);
        for (int kmh = 0; kmh <= 320; kmh += 20) {
            const double fraction = static_cast<double>(kmh) / speedometerFullScaleKmh;
            if (kmh % 40 == 0)
                drawTick(speedCx, speedCy, fraction, 58.5f, 68.5f, 1.9f, rgba(0.72f, 0.94f, 1.0f, 0.95f));
            else
                drawTick(speedCx, speedCy, fraction, 63.5f, 68.5f, 1.15f, rgba(0.46f, 0.62f, 0.72f, 0.62f));
        }
        for (int kmh = 0; kmh <= 320; kmh += 80) {
            float lx, ly;
            dialPoint(speedCx, speedCy, kmh / speedometerFullScaleKmh, 48.5f, lx, ly);
            textAt(lx, ly, 1.02f, std::to_string(kmh), rgba(0.82f, 0.93f, 0.98f, 0.95f));
        }
        text(speedCx, 43.0f, 0.82f, "SPEED", rgba(0.55f, 0.75f, 0.84f, 0.9f), 1);
        text(speedCx, speedCy + 23.0f, 2.25f, fixed(speedKmh, 0), speedBright, 1);
        text(speedCx, speedCy + 49.0f, 0.98f, "KM/H", speedColor, 1);
        text(speedCx, speedCy + 61.5f, 0.84f, "MPH " + fixed(kmhToMph(speedKmh), 0), muted, 1);
        drawNeedle(speedCx, speedCy, speedometerAngleDeg(speedKmh), speedBright);

        // Tachometer: orange/red dial with redline band derived from engine limit.
        drawDialBase(rpmCx, rpmCy);
        const double limitFraction = tachometerLimitFraction(limitRpm);
        const float redStart = static_cast<float>(gaugeSweepStartDeg + limitFraction * gaugeSweepDeg);
        const float redEnd = static_cast<float>(gaugeSweepStartDeg + gaugeSweepDeg);
        const int redSegments = std::max(4, static_cast<int>(std::ceil((1.0 - limitFraction) * 46.0)));
        addArcBand(b, px(rpmCx), py(rpmCy), 70.8f * scale, 77.0f * scale, redStart, redEnd,
                   rgba(1.0f, 0.24f, 0.18f, 0.90f), redSegments);
        drawProgressArc(rpmCx, rpmCy, tachometerFraction(rpm, limitRpm),
                        warning ? (limiterActive ? redColor : amber) : rpmColor, 72.6f, 75.2f);
        const int fullK = static_cast<int>(std::lround(fullScaleRpm / 1000.0));
        const int fullScaleInt = static_cast<int>(std::lround(fullScaleRpm));
        for (int rpmTick = 0; rpmTick <= fullScaleInt; rpmTick += 250) {
            const double fraction = gaugeFraction(static_cast<double>(rpmTick), fullScaleRpm);
            if (rpmTick % 1000 == 0)
                drawTick(rpmCx, rpmCy, fraction, 58.5f, 68.5f, 1.9f, rgba(0.90f, 0.94f, 0.98f, 0.95f));
            else
                drawTick(rpmCx, rpmCy, fraction, 63.5f, 68.5f, 1.1f, rgba(0.52f, 0.63f, 0.72f, 0.58f));
        }
        drawTick(rpmCx, rpmCy, limitFraction, 56.5f, 69.5f, 2.3f, redColor);
        drawTick(rpmCx, rpmCy, gaugeFraction(idleRpm, fullScaleRpm), 66.5f, 70.5f, 1.6f, blue);
        for (int k = 0; k <= fullK; ++k) {
            float lx, ly;
            dialPoint(rpmCx, rpmCy, (k * 1000.0) / fullScaleRpm, 48.5f, lx, ly);
            textAt(lx, ly, 1.0f, std::to_string(k), rgba(0.86f, 0.93f, 0.97f, 0.95f));
        }
        text(rpmCx, 43.0f, 0.82f, "x1000", rgba(0.70f, 0.76f, 0.82f, 0.86f), 1);
        const Color digitalRpmColor = limiterActive ? redColor : (warning ? amber : white);
        text(rpmCx, rpmCy + 23.0f, 2.05f, fixed(rpm, 0), digitalRpmColor, 1);
        text(rpmCx, rpmCy + 48.0f, 0.98f, "RPM", warning ? amber : muted, 1);
        text(rpmCx, rpmCy + 61.5f, 0.84f, "LIMIT " + fixed(limitRpm), warning ? amber : muted, 1);
        drawNeedle(rpmCx, rpmCy, tachometerAngleDeg(rpm, limitRpm), rpmColor);

        // Central gear, transmission mode, limiter warning and idle/redline info.
        const float consoleX = 194.0f, consoleW = 212.0f, consoleY = 34.0f, consoleH = 168.0f;
        const float consoleCx = consoleX + consoleW * 0.5f;
        rect(consoleX, consoleY, consoleW, consoleH, rgba(0.016f, 0.025f, 0.035f, 0.90f));
        rect(consoleX, consoleY, consoleW, 1.0f, rgba(0.20f, 0.29f, 0.36f, 0.75f));
        rect(consoleX, consoleY + consoleH - 1.0f, consoleW, 1.0f, rgba(0.20f, 0.29f, 0.36f, 0.75f));
        rect(consoleX, consoleY, 1.0f, consoleH, rgba(0.16f, 0.23f, 0.29f, 0.55f));
        rect(consoleX + consoleW - 1.0f, consoleY, 1.0f, consoleH, rgba(0.16f, 0.23f, 0.29f, 0.55f));
        const std::string gearLabel = frame.gear > 0 ? std::to_string(frame.gear)
            : frame.gear == 0 ? std::string("N") : std::string("R");
        const Color gearColor = frame.gear > 0 ? accent : (frame.gear == 0 ? white : amber);
        text(consoleCx, 40.5f, 0.90f, "GEAR", muted, 1);
        if (ghostAvailable_)
            text(consoleX + consoleW - 9.0f, 41.0f, 0.88f, "GHOST", blue, 2);
        text(consoleCx, 51.0f, 5.2f, gearLabel, gearColor, 1);
        rect(consoleCx - 21.0f, 113.5f, 42.0f, 1.8f, withAlpha(gearColor, 0.78f));
        const std::string modeLabel = gearboxChoiceLabel_.empty()
            ? std::string(gearboxLabel(gearboxType_)) : gearboxChoiceLabel_;
        text(consoleCx, 120.0f, 1.12f, modeLabel, rgba(0.80f, 0.87f, 0.93f, 0.95f), 1);
        rect(consoleX + 18.0f, 138.0f, consoleW - 36.0f, 1.0f, rgba(0.20f, 0.29f, 0.36f, 0.62f));
        const float pillX = consoleCx - 86.0f, pillY = 144.0f, pillW = 172.0f, pillH = 27.0f;
        if (warning) {
            const Color pill = limiterActive ? redColor : amber;
            const std::string label = limiterWarningLabel(frame.gear, rpm, limitRpm);
            if (blinkOn) {
                rect(pillX, pillY, pillW, pillH, withAlpha(pill, 0.95f));
                text(consoleCx, pillY + 6.5f, 1.30f, label, rgba(0.025f, 0.030f, 0.040f, 1.0f), 1);
            } else {
                rect(pillX, pillY, pillW, pillH, rgba(0.050f, 0.035f, 0.030f, 0.92f));
                rect(pillX, pillY, pillW, 1.2f, withAlpha(pill, 0.85f));
                rect(pillX, pillY + pillH - 1.2f, pillW, 1.2f, withAlpha(pill, 0.85f));
                rect(pillX, pillY, 1.2f, pillH, withAlpha(pill, 0.85f));
                rect(pillX + pillW - 1.2f, pillY, 1.2f, pillH, withAlpha(pill, 0.85f));
                text(consoleCx, pillY + 6.5f, 1.30f, label, pill, 1);
            }
        } else {
            rect(pillX, pillY, pillW, pillH, rgba(0.034f, 0.048f, 0.061f, 0.88f));
            rect(pillX, pillY, pillW, 1.0f, rgba(0.20f, 0.29f, 0.36f, 0.55f));
            text(consoleCx, pillY + 7.0f, 1.22f, "LIMIT " + fixed(limitRpm) + " RPM", muted, 1);
        }
        text(consoleCx, 179.0f, 0.86f, "IDLE " + fixed(idleRpm) + "  REDLINE " + fixed(limitRpm), muted, 1);
    }

    void drawHud(const FrameState& frame, const CameraSettings& camera, Builder& b) {
        const float width = static_cast<float>(width_);
        const float height = static_cast<float>(height_);
        const float sidebar = 342.0f;
        const float sx = width - sidebar;
        // Scale sidebar content vertically for shorter windows so the controls
        // guide (anchored above the fixed status block) never overlaps it.
        // 730 units include the existing 684-unit content block plus the two
        // compact ASSISTS status rows.
        const float layoutK = std::clamp((height - 208.0f) / 730.0f, 0.60f, 1.0f);
        const float s = 1.90f * layoutK; // HUD font scale
        const float hudSmall = 1.50f;
        const Color panel{0.035f, 0.048f, 0.062f, 0.88f};
        const Color white{0.91f, 0.95f, 0.98f, 1.0f};
        const Color muted{0.58f, 0.66f, 0.73f, 1.0f};
        const Color accent{0.34f, 0.88f, 0.80f, 1.0f};
        const Color amber{0.97f, 0.67f, 0.36f, 1.0f};
        const Color blue{0.43f, 0.67f, 0.96f, 1.0f};
        const Color barBack{0.13f, 0.18f, 0.23f, 1.0f};
        addRect(b, sx, 0, sidebar, height, panel);
        addRect(b, sx, 0, 2, height, rgba(0.22f, 0.31f, 0.38f, 1.0f));
        // Clickable engine selector in the upper-left of the viewport.
        addRect(b, engineButtonX, engineButtonY, engineButtonWidth, engineButtonHeight, panel);
        addRect(b, engineButtonX, engineButtonY, engineButtonWidth, 1.0f, rgba(0.22f, 0.31f, 0.38f, 0.9f));
        addText(b, fontInfo_, engineButtonX + 12.0f, engineButtonY + 7.0f, 1.25f, "ENGINE", muted);
        addText(b, fontInfo_, engineButtonX + 12.0f, engineButtonY + 23.0f, 1.75f, engineChoiceLabel_, accent);
        const std::string choiceHint = "CLICK / F1";
        addText(b, fontInfo_, engineButtonX + engineButtonWidth - 10.0f - textWidth(fontInfo_, choiceHint, 1.25f),
                engineButtonY + 25.0f, 1.25f, choiceHint, muted);
        // Clickable gearbox selector beneath the engine selector.
        addRect(b, gearboxButtonX, gearboxButtonY, gearboxButtonWidth, gearboxButtonHeight, panel);
        addRect(b, gearboxButtonX, gearboxButtonY, gearboxButtonWidth, 1.0f, rgba(0.22f, 0.31f, 0.38f, 0.9f));
        addText(b, fontInfo_, gearboxButtonX + 12.0f, gearboxButtonY + 7.0f, 1.25f, "GEARBOX", muted);
        addText(b, fontInfo_, gearboxButtonX + 12.0f, gearboxButtonY + 23.0f, 1.75f, gearboxChoiceLabel_, accent);
        const std::string gearboxHint = "CLICK / F2";
        addText(b, fontInfo_, gearboxButtonX + gearboxButtonWidth - 10.0f - textWidth(fontInfo_, gearboxHint, 1.25f),
                gearboxButtonY + 25.0f, 1.25f, gearboxHint, muted);
        // Clickable dyno chart visibility toggle beneath the gearbox selector.
        addRect(b, dynoButtonX, dynoButtonY, dynoButtonWidth, dynoButtonHeight, panel);
        addRect(b, dynoButtonX, dynoButtonY, dynoButtonWidth, 1.0f, rgba(0.22f, 0.31f, 0.38f, 0.9f));
        addText(b, fontInfo_, dynoButtonX + 12.0f, dynoButtonY + 7.0f, 1.25f, "DYNO CHART", muted);
        addText(b, fontInfo_, dynoButtonX + 12.0f, dynoButtonY + 23.0f, 1.75f,
                dynoVisible_ ? "ON" : "OFF", dynoVisible_ ? accent : amber);
        const std::string dynoHint = "CLICK / G";
        addText(b, fontInfo_, dynoButtonX + dynoButtonWidth - 10.0f - textWidth(fontInfo_, dynoHint, 1.25f),
                dynoButtonY + 25.0f, 1.25f, dynoHint, muted);
        // Clickable gauge cluster visibility toggle beneath the dyno chart selector.
        addRect(b, gaugeButtonX, gaugeButtonY, gaugeButtonWidth, gaugeButtonHeight, panel);
        addRect(b, gaugeButtonX, gaugeButtonY, gaugeButtonWidth, 1.0f, rgba(0.22f, 0.31f, 0.38f, 0.9f));
        addText(b, fontInfo_, gaugeButtonX + 12.0f, gaugeButtonY + 7.0f, 1.25f, "GAUGES", muted);
        addText(b, fontInfo_, gaugeButtonX + 12.0f, gaugeButtonY + 23.0f, 1.75f,
                gaugesVisible_ ? "ON" : "OFF", gaugesVisible_ ? accent : amber);
        const std::string gaugeHint = "CLICK / H";
        addText(b, fontInfo_, gaugeButtonX + gaugeButtonWidth - 10.0f - textWidth(fontInfo_, gaugeHint, 1.25f),
                gaugeButtonY + 25.0f, 1.25f, gaugeHint, muted);
        // Clickable track selector beneath the gauge toggle.
        addRect(b, trackButtonX, trackButtonY, trackButtonWidth, trackButtonHeight, panel);
        addRect(b, trackButtonX, trackButtonY, trackButtonWidth, 1.0f, rgba(0.22f, 0.31f, 0.38f, 0.9f));
        addText(b, fontInfo_, trackButtonX + 12.0f, trackButtonY + 7.0f, 1.25f, "TRACK", muted);
        addText(b, fontInfo_, trackButtonX + 12.0f, trackButtonY + 23.0f, 1.75f, trackChoiceLabel_, accent);
        const std::string trackHint = "CLICK / F3";
        addText(b, fontInfo_, trackButtonX + trackButtonWidth - 10.0f - textWidth(fontInfo_, trackHint, 1.25f),
                trackButtonY + 25.0f, 1.25f, trackHint, muted);
        // Clickable driveline AWD/RWD/FWD selector beneath the track selector.
        addRect(b, drivelineButtonX, drivelineButtonY, drivelineButtonWidth, drivelineButtonHeight, panel);
        addRect(b, drivelineButtonX, drivelineButtonY, drivelineButtonWidth, 1.0f, rgba(0.22f, 0.31f, 0.38f, 0.9f));
        addText(b, fontInfo_, drivelineButtonX + 12.0f, drivelineButtonY + 7.0f, 1.25f, "DRIVELINE", muted);
        addText(b, fontInfo_, drivelineButtonX + 12.0f, drivelineButtonY + 23.0f, 1.75f, drivelineChoiceLabel_, accent);
        const std::string drivelineHint = "CLICK / F4";
        addText(b, fontInfo_, drivelineButtonX + drivelineButtonWidth - 10.0f - textWidth(fontInfo_, drivelineHint, 1.25f),
                drivelineButtonY + 25.0f, 1.25f, drivelineHint, muted);
        // Clickable live assist on/off selector beneath the driveline selector.
        addRect(b, assistButtonX, assistButtonY, assistButtonWidth, assistButtonHeight, panel);
        addRect(b, assistButtonX, assistButtonY, assistButtonWidth, 1.0f, rgba(0.22f, 0.31f, 0.38f, 0.9f));
        addText(b, fontInfo_, assistButtonX + 12.0f, assistButtonY + 7.0f, 1.25f, "ASSISTS", muted);
        int assistOnCount = 0;
        for (const auto& info : driveAssistPresets)
            if (driveAssistEnabled(assistSettings_, info.assist)) ++assistOnCount;
        const std::string assistSummary = assistOnCount == static_cast<int>(driveAssistPresets.size())
            ? "ALL ON" : assistOnCount == 0 ? "ALL OFF" : std::to_string(assistOnCount) + "/6 ON";
        addText(b, fontInfo_, assistButtonX + 12.0f, assistButtonY + 23.0f, 1.75f, assistSummary,
                assistOnCount == static_cast<int>(driveAssistPresets.size()) ? accent : amber);
        const std::string assistHint = "CLICK / F5";
        addText(b, fontInfo_, assistButtonX + assistButtonWidth - 10.0f - textWidth(fontInfo_, assistHint, 1.25f),
                assistButtonY + 25.0f, 1.25f, assistHint, muted);
        if (dynoVisible_) drawDynoChart(frame, b);
        if (gaugesVisible_) drawGaugeCluster(frame, b);
        // Modern glass HUD track map in the lower-left corner of the main viewport.
        const auto mapLayout = minimapPanelLayout(width, height, !minimap_.empty());
        hudMapVisible_ = mapLayout.visible;
        if (mapLayout.visible) {
            prepareMinimap(mapLayout);
            minimap_.draw(b, fontInfo_, mapLayout,
                          static_cast<float>(frame.vehicle.x), static_cast<float>(frame.vehicle.y),
                          static_cast<float>(frame.vehicle.yaw), frame.telemetry.lapTime,
                          ghost_, ghostAvailable_);
        }
        float y = 18.0f;
        auto line = [&](const std::string& label, const std::string& value, Color valueColor) {
            addText(b, fontInfo_, sx + 18, y, s, label, muted);
            if (!value.empty()) addText(b, fontInfo_, sx + sidebar - 18 - textWidth(fontInfo_, value, s), y, s, value, valueColor);
            y += 23.0f * layoutK;
        };
        auto heading = [&](const std::string& text, Color color) {
            addText(b, fontInfo_, sx + 18, y, 2.25f * layoutK, text, color);
            y += 28.0f * layoutK;
        };
        addText(b, fontInfo_, sx + 18, y, 2.8f * layoutK, "KINETRA DRIVE", white);
        y += 34.0f * layoutK;
        const std::string engineLabel = engineLabelFor(frame.visual);
        const bool compactLabel = engineLabel == "INLINE-6" || engineLabel == "BOXER-6" || engineLabel == "INLINE-4";
        addText(b, fontInfo_, sx + 18, y, (compactLabel ? 1.52f : 1.75f) * layoutK,
                "DRIVELINE VIEW  /  14-DOF " + std::string(driveLayoutLabel(frame.visual.layout)) + " " + engineLabel, accent);
        y += 34.0f * layoutK;
        // Speed and gear.
        addText(b, fontInfo_, sx + 18, y - 4.0f * layoutK, 4.8f * layoutK, fixed(frame.telemetry.speedKmh, 1), white);
        addText(b, fontInfo_, sx + sidebar - 74, y + 18.0f * layoutK, 1.75f * layoutK, "KM/H", muted);
        y += 50.0f * layoutK;
        line("GEAR", frame.gear > 0 ? std::to_string(frame.gear)
             : frame.gear == 0 ? std::string("N") : std::string("R"), accent);
        line("RPM", fixed(frame.telemetry.rpm), white);
        const double sidebarLimitRpm = frame.visual.limitRpm > 100.0 ? frame.visual.limitRpm : 8250.0;
        const bool sidebarWarning = tachometerWarningActive(frame.telemetry.rpm, sidebarLimitRpm);
        const float rpmBarH = std::max(5.0f, 8.0f * layoutK);
        addRect(b, sx + 18, y, sidebar - 36, rpmBarH, barBack);
        addRect(b, sx + 18, y, (sidebar - 36) * static_cast<float>(gaugeFraction(frame.telemetry.rpm, sidebarLimitRpm)), rpmBarH,
                sidebarWarning ? amber : accent);
        y += 22.0f * layoutK;
        const float barOffset = 5.0f * layoutK;
        const float barH = std::max(6.0f, 9.0f * layoutK);
        auto bar = [&](const std::string& label, double value, Color color) {
            addText(b, fontInfo_, sx + 18, y, s, label, muted);
            addRect(b, sx + 108, y + barOffset, sidebar - 126, barH, barBack);
            addRect(b, sx + 108, y + barOffset, (sidebar - 126) * std::clamp(static_cast<float>(value), 0.0f, 1.0f), barH, color);
            y += 23.0f * layoutK;
        };
        bar("THR", frame.telemetry.throttle, accent);
        bar("BRK", frame.telemetry.brake, amber);
        bar("CLU", frame.telemetry.clutch, blue);
        // Steer centered bar.
        addText(b, fontInfo_, sx + 18, y, s, "STEER", muted);
        const float center = sx + 108 + (sidebar - 126) * 0.5f;
        addRect(b, sx + 108, y + barOffset, sidebar - 126, barH, barBack);
        const float steerW = -(sidebar - 126) * 0.5f * std::clamp(static_cast<float>(frame.telemetry.steer), -1.0f, 1.0f);
        addRect(b, std::min(center, center + steerW), y + barOffset, std::abs(steerW) + 2.0f, barH, blue);
        y += 34.0f * layoutK;
        addRect(b, sx + 18, y, sidebar - 36, 1, rgba(0.20f, 0.28f, 0.34f, 1.0f));
        y += 10.0f * layoutK;
        line("LAP", std::to_string(frame.telemetry.laps), white);
        line("CURRENT", fixed(frame.telemetry.lapTime, 2) + " S", white);
        line("BEST", frame.telemetry.bestLapTime > 0 ? fixed(frame.telemetry.bestLapTime, 2) + " S" : "--", accent);
        line("LAST", frame.telemetry.lastLapTime > 0 ? fixed(frame.telemetry.lastLapTime, 2) + " S" : "--", white);
        y += 2.0f * layoutK;
        addRect(b, sx + 18, y, sidebar - 36, 1, rgba(0.20f, 0.28f, 0.34f, 1.0f));
        y += 10.0f * layoutK;
        addText(b, fontInfo_, sx + 18, y, s, frame.telemetry.offTrack ? "OFF TRACK - LOW GRIP" : "TRACK LIMITS OK",
                frame.telemetry.offTrack ? amber : accent);
        y += 23.0f * layoutK;
        if (frame.telemetry.wrongWay) { addText(b, fontInfo_, sx + 18, y, s, "WRONG WAY", amber); y += 23.0f * layoutK; }
        if (frame.telemetry.stalled) { addText(b, fontInfo_, sx + 18, y, s, "STALLED - PRESS R", amber); y += 23.0f * layoutK; }
        else if (!frame.telemetry.engineRunning) { addText(b, fontInfo_, sx + 18, y, s, "STARTING ENGINE", muted); y += 23.0f * layoutK; }
        else { addText(b, fontInfo_, sx + 18, y, s, "ENGINE RUNNING", accent); y += 23.0f * layoutK; }
        // Driver-aid status line.
        if (frame.telemetry.autoHolding) { addText(b, fontInfo_, sx + 18, y, s, "AUTO HOLD", accent); y += 23.0f * layoutK; }
        else if (frame.telemetry.stabilityActive) { addText(b, fontInfo_, sx + 18, y, s, "STABILITY ASSIST ACTIVE", blue); y += 23.0f * layoutK; }
        else if (frame.telemetry.barrierContact) { addText(b, fontInfo_, sx + 18, y, s, "BARRIER CONTACT", amber); y += 23.0f * layoutK; }
        // Compact live ASSISTS status: two rows of three tokens with ON/OFF and
        // active highlights for ESC / AUTO-HOLD. Disabled systems are amber.
        {
            const auto& telemetry = frame.telemetry;
            auto drawAssistToken = [&](float tx, float ty, const DriveAssistInfo& info, bool enabled, bool active) {
                const std::string state = enabled ? (active ? "ACT" : "ON") : "OFF";
                const Color color = !enabled ? amber : (active ? blue : accent);
                addText(b, fontInfo_, tx, ty, s, std::string(info.shortLabel) + " " + state, color);
            };
            const float colW = (sidebar - 36.0f) / 3.0f;
            const float row1 = y;
            const float row2 = y + 23.0f * layoutK;
            for (std::size_t i = 0; i < driveAssistPresets.size(); ++i) {
                const auto& info = driveAssistPresets[i];
                const bool enabled = driveAssistEnabled(assistSettings_, info.assist);
                const bool active = (info.assist == DriveAssist::stabilityAssist && telemetry.stabilityActive)
                    || (info.assist == DriveAssist::autoHold && telemetry.autoHolding);
                drawAssistToken(sx + 18.0f + colW * static_cast<float>(i % 3),
                                (i < 3 ? row1 : row2), info, enabled, active);
            }
            y += 46.0f * layoutK;
        }
        // Physics debug panel: body attitude and per-wheel loads/suspension.
        heading("PHYSICS", muted);
        line("ROLL/PITCH", fixed(frame.vehicle.roll / degrees, 1) + " / " + fixed(frame.vehicle.pitch / degrees, 1) + " DEG", white);
        line("STEER/AY", fixed(frame.telemetry.steeringAngle / degrees, 1) + " DEG / "
             + fixed(frame.telemetry.lateralAcceleration, 1) + " MS2", white);
        line("F.SLIP", fixed(frame.telemetry.frontSlipAngle / degrees, 1) + " DEG", white);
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
        static const char* cameras[] = {"CHASE", "FRONT", "ORBIT", "ENGINE"};
        line("CAMERA", cameras[std::clamp(camera.mode, 0, 3)], white);
        // Controls guide, anchored above the fixed bottom status block so it
        // never collides with the status text or the scaled content above.
        const float guideY = height - 182.0f;
        addRect(b, sx + 18, guideY, sidebar - 36, 1, rgba(0.20f, 0.28f, 0.34f, 1.0f));
        float guideLine = guideY + 10.0f;
        addText(b, fontInfo_, sx + 18, guideLine, hudSmall, "W/S GAS/BRAKE  A/D STEER  1-4 CAM", muted); guideLine += 19.0f;
        const char* shiftGuide = "E/Q SHIFT UP/DOWN  AUTO SHIFT";
        if (gearboxType_ == GearboxType::manual) shiftGuide = "E/Q SHIFT UP/DOWN  SHIFT CLUTCH";
        else if (gearboxType_ == GearboxType::sequential) shiftGuide = "E/Q SHIFT UP/DOWN  NO CLUTCH";
        else if (gearboxType_ == GearboxType::dct) shiftGuide = "E/Q OVERRIDE  AUTO SHIFT";
        else if (gearboxType_ == GearboxType::automatic) shiftGuide = "AUTO SHIFT";
        addText(b, fontInfo_, sx + 18, guideLine, hudSmall, shiftGuide, muted); guideLine += 19.0f;
        addText(b, fontInfo_, sx + 18, guideLine, hudSmall, "SPACE HANDBRAKE  R REV  BKSP RESET", muted); guideLine += 19.0f;
        addText(b, fontInfo_, sx + 18, guideLine, hudSmall, "G DYNO  H GAUGES  F1-F5 SELECT", muted);
        // Bottom status.
        const float bottom = height - 88.0f;
        addText(b, fontInfo_, sx + 18, bottom, hudSmall,
                "FPS " + fixed(frame.fps, 0) + "  LOW " + fixed(frame.frameMsP99 > 1e-6 ? 1000.0 / frame.frameMsP99 : 0.0, 0)
                + "  PHYS " + fixed(frame.throughput, 2) + "X", muted);
        addText(b, fontInfo_, sx + 18, bottom + 19.0f, hudSmall,
                "FRAME " + fixed(frame.frameMsAvg, 1) + " MS  P99 " + fixed(frame.frameMsP99, 1) + " MS", muted);
        if (frame.audioLatencyMs >= 0)
            addText(b, fontInfo_, sx + 18, bottom + 38.0f, hudSmall,
                    "AUDIO " + fixed(frame.audioLatencyMs, 0) + " MS  " + std::to_string(frame.audioUnderruns) + " STARVED", muted);
        else
            addText(b, fontInfo_, sx + 18, bottom + 38.0f, hudSmall, "AUDIO DEVICE UNAVAILABLE", muted);
        addText(b, fontInfo_, sx + 18, bottom + 57.0f, hudSmall,
                "OPENGL 3D  " + fixed(static_cast<double>(width_), 0) + "X" + fixed(static_cast<double>(height_), 0)
                + "  ESC QUIT", muted);
        if (!frame.error.empty())
            addText(b, fontInfo_, sx + 18, height - 110.0f, hudSmall, frame.error, amber);
    }

    HWND window_{};
    HDC dc_{};
    HGLRC context_{};
    std::unique_ptr<GL3> gl_;
    GLuint program_{}, skyProgram_{}, depthProgram_{};
    GLint uModel_{}, uMVP_{}, uLightVP_{}, uEye_{}, uLight_{}, uFogColor_{}, uFogDensity_{};
    GLint uAlpha_{}, uUnlit_{}, uTextMode_{}, uUseShadow_{}, uUseFarShadow_{}, uDirectOutput_{};
    GLint uNearPcfRadius_{}, uFarPcfRadius_{}, uShadowTexel_{}, uShadowFarTexel_{};
    GLint uFarNormalOffset_{}, uFarBias_{}, uFarSlopeBias_{}, uLightVPFar_{};
    GLint uSkyZenith_{}, uShadowMap_{}, uShadowMapFar_{}, uFont_{};
    GLint skyHorizon_{}, skyZenith_{}, skyLight_{}, skyCamForward_{}, skyCamRight_{}, skyCamUp_{};
    GLint skyProjScale_{}, skyProjShift_{}, skyDirect_{}, depthMVP_{};
    GLuint staticVao_{}, staticVbo_{}, dynamicVao_{}, dynamicVbo_{}, skyVao_{};
    MeshInfo staticMesh_;
    GLuint carStaticVao_{}, carStaticVbo_{}, carStaticTransVao_{}, carStaticTransVbo_{};
    GLuint wheelVao_{}, wheelVbo_{}, tireVao_{}, tireVbo_{}, caliperVao_{}, caliperVbo_{};
    MeshInfo carStaticMesh_, carStaticTransMesh_, wheelMesh_, tireMesh_, caliperMesh_;
    bool carStaticBuilt_{};
    std::array<M4, 4> frameUprightTransforms_{}, frameWheelTransforms_{};
    std::array<V3,4> contactNormal_{};
    std::array<float,4> contactOffset_{};
    GLint uContactNormal_{},uContactOffset_{},depthContactNormal_{},depthContactOffset_{};
    FontAtlasInfo fontInfo_;
    GLuint fontTexture_{};
    GLuint shadowFbo_{}, shadowTex_{}, shadowFarFbo_{}, shadowFarTex_{};
    int shadowSize_{2048};
    bool farShadowEnabled_{};
    GraphicsQuality quality_{GraphicsQuality::high};
    GraphicsQualitySettings qualitySettings_{};
    PostFx post_;
    std::string graphicsError_;
    GLuint gpuQueries_[3]{};
    int gpuQueryCursor_{}, gpuQueryPending_[3]{}, gpuActiveQuery_{-1};
    double gpuAccum_{};
    int gpuCount_{};
    bool gpuSkipNextSample_{};
    GenQueriesFn genQueries_{};
    BeginQueryFn beginQuery_{};
    EndQueryFn endQuery_{};
    GetQueryObjectivFn getQueryObjectiv_{};
    GetQueryObjectui64vFn getQueryObjectui64v_{};
    int width_{1440}, height_{900};
    // Linear HDR radiance for the procedural sky/fog; tone mapped by the post pass.
    const V3 skyHorizonColor_{0.22f, 0.40f, 0.78f};
    const V3 skyZenithColor_{0.010f, 0.050f, 0.22f};
    std::unique_ptr<Track> track_;
    VehicleConfig config_;
    std::string driver_;
    std::string engineChoiceLabel_{"V8"};
    std::string trackChoiceLabel_{"OVAL"};
    std::string drivelineChoiceLabel_{"AWD"};
    GearboxType gearboxType_{GearboxType::dct};
    std::string gearboxChoiceLabel_{"DCT"};
    DriveAssistSettings assistSettings_{};
    DynoView dynoView_;
    bool dynoVisible_{true};
    bool gaugesVisible_{true};
    bool vsync_{};
    std::array<double, 4> visualWheelAngle_{};
    bool cameraInitialized_{};
    V3 smoothedEye_{}, smoothedTarget_{};
    FrameState visualFrame_;
    LapGhost ghost_;
    bool ghostAvailable_{};
    Builder skidMarks_;
    std::array<V3, 4> skidPrevious_{};
    std::array<bool, 4> skidActive_{};
    float lastMarkCarX_{}, lastMarkCarY_{};
    bool lastMarkCarValid_{};
    MinimapGeometry minimap_;
    GLuint hudMapVao_{}, hudMapVbo_{};
    MeshInfo hudMapMesh_;
    std::uint64_t hudMapRevision_{};
    bool hudMapVisible_{};
};

// ---------------------------------------------------------------------------
// Win32 application
// ---------------------------------------------------------------------------
// Background dyno-curve jobs stay off the performance cores used by the physics
// dispatch when the host exposes a hybrid topology with efficiency cores.
std::uintptr_t efficiencyCoreAffinityMask() {
#ifdef _WIN32
    DWORD length = 0;
    GetLogicalProcessorInformationEx(RelationProcessorCore, nullptr, &length);
    if (length == 0) return 0;
    std::vector<unsigned char> buffer(length);
    if (!GetLogicalProcessorInformationEx(RelationProcessorCore,
            reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX>(buffer.data()), &length)) return 0;
    const auto entryAt = [&](DWORD offset) {
        return reinterpret_cast<const SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(buffer.data() + offset);
    };
    unsigned highest = 0;
    bool any = false;
    for (DWORD offset = 0; offset < length;) {
        const auto* entry = entryAt(offset);
        if (entry->Relationship == RelationProcessorCore) {
            if (!any || entry->Processor.EfficiencyClass > highest) {
                highest = entry->Processor.EfficiencyClass;
                any = true;
            }
        }
        offset += entry->Size;
    }
    if (!any) return 0;
    DWORD_PTR process = 0, system = 0;
    if (!GetProcessAffinityMask(GetCurrentProcess(), &process, &system)) process = ~DWORD_PTR(0);
    std::uintptr_t mask = 0;
    for (DWORD offset = 0; offset < length;) {
        const auto* entry = entryAt(offset);
        if (entry->Relationship == RelationProcessorCore && entry->Processor.EfficiencyClass < highest
            && entry->Processor.GroupCount > 0 && entry->Processor.GroupMask[0].Group == 0) {
            mask |= static_cast<std::uintptr_t>(entry->Processor.GroupMask[0].Mask)
                  & static_cast<std::uintptr_t>(process);
        }
        offset += entry->Size;
    }
    return mask;
#else
    return 0;
#endif
}

class DriveApplication {
public:
    explicit DriveApplication(Options options) : options_(std::move(options)) {
        camera_.mode = options_.camera;
    }
    ~DriveApplication() {
        stopDynoWorker();
    }

    int run(HINSTANCE instance, int show) {
        dynoVisible_ = !options_.hideDyno;
        gaugesVisible_ = !options_.hideGauges;
        windowClass_.cbSize = sizeof(windowClass_);
        windowClass_.hInstance = instance;
        windowClass_.lpfnWndProc = windowProc;
        const bool automatedCapture=options_.autopilot&&!options_.capture.empty();
        windowClass_.lpszClassName = automatedCapture?L"KinetraVisualCapture3D":L"KinetraDrive3D";
        windowClass_.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        windowClass_.hbrBackground = nullptr;
        if (!RegisterClassExW(&windowClass_)) throw std::runtime_error("could not register drive window class");
        const wchar_t* windowTitle=automatedCapture?L"Kinetra Dynamics | Visual capture":L"Kinetra Dynamics | 3D Drive";
        DWORD style=WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN;
        int windowWidth=1460,windowHeight=940;
        if(automatedCapture) {
            style&=~(WS_THICKFRAME|WS_MAXIMIZEBOX);
            RECT rect{0,0,1434,869};
            if(!AdjustWindowRectEx(&rect,style,FALSE,0)) throw std::runtime_error("could not size capture window");
            windowWidth=rect.right-rect.left;
            windowHeight=rect.bottom-rect.top;
        }
        window_ = CreateWindowExW(0, windowClass_.lpszClassName, windowTitle, style,
                                  CW_USEDEFAULT,CW_USEDEFAULT,windowWidth,windowHeight,nullptr,nullptr,instance,this);
        if (!window_) throw std::runtime_error("could not create drive window");
        std::array<wchar_t, 32768> executable{};
        const auto count = GetModuleFileNameW(nullptr, executable.data(), static_cast<DWORD>(executable.size()));
        executablePath_ = std::filesystem::path(std::wstring_view(executable.data(), count));
        if (!options_.engine.empty() || options_.config.empty()) {
            options_.config = !options_.engine.empty()
                ? engineConfigPath(executablePath_, options_.engine)
                : defaultConfigPath(executablePath_);
        }
        engineChoice_ = 0;
        bool matchedPreset = false;
        for (std::size_t i = 0; i < enginePresets.size(); ++i) {
            const auto& preset = enginePresets[i];
            if ((!options_.engine.empty() && options_.engine == preset.id)
                || (options_.engine.empty() && options_.config.filename() == std::string(preset.id) + ".json")) {
                engineChoice_ = static_cast<int>(i);
                engineChoiceId_ = std::string(preset.id);
                engineChoiceName_ = std::string(preset.label);
                matchedPreset = true;
                break;
            }
        }
        if (!matchedPreset) {
            engineChoiceId_ = options_.config.stem().string();
            try {
                const auto cfg = loadConfig(options_.config);
                VisualEngineInfo info;
                info.valid = true;
                info.count = static_cast<int>(cfg.banks.size());
                info.bankAngle = cfg.bankAngle;
                engineChoiceName_ = engineLabelFor(info);
            } catch (...) {
                engineChoiceName_ = "CUSTOM";
            }
        }
        if (options_.autopilot && !options_.gearboxExplicit) options_.gearbox = GearboxType::automatic;
        gearboxChoice_ = 0;
        for (std::size_t i = 0; i < gearboxPresets.size(); ++i) {
            if (gearboxPresets[i].type == options_.gearbox) {
                gearboxChoice_ = static_cast<int>(i);
                break;
            }
        }
        if (options_.threads == 0) options_.threads = defaultWorkerCount();
        drivePreset_ = options_.preset.empty() ? defaultDrivePreset() : loadDrivePreset(options_.preset);
        if (options_.trackExplicit) applyTrackPreset(drivePreset_, executablePath_, options_.track);
        if (options_.drivelineExplicit) applyDriveLayout(drivePreset_, options_.driveline);
        options_.steeringOverrides.applyTo(drivePreset_.steering);
        options_.assists.steeringYawRateAssist = drivePreset_.steering.yawRateAssist;
        drivePreset_.validate();
        trackChoice_ = 0;
        trackChoiceId_ = std::string(trackPresets.front().idName);
        trackChoiceName_ = std::string(trackPresets.front().label);
        const TrackId initialTrack = options_.trackExplicit ? options_.track
            : (options_.preset.empty() ? TrackId::oval : inferTrackId(options_.preset));
        for (std::size_t i = 0; i < trackPresets.size(); ++i) {
            if (trackPresets[i].id == initialTrack) {
                trackChoice_ = static_cast<int>(i);
                trackChoiceId_ = std::string(trackPresets[i].idName);
                trackChoiceName_ = std::string(trackPresets[i].label);
                break;
            }
        }
        trackConfig_ = drivePreset_.track;
        vehicleConfig_ = drivePreset_.vehicle;
        if (!options_.ghost.empty() && std::filesystem::exists(options_.ghost))
            ghost_ = loadLapGhost(options_.ghost);
        track_ = std::make_unique<Track>(trackConfig_);
        trackLength_ = track_->length();
        startEngineSession();
        ShowWindow(window_, options_.capture.empty() ? show : SW_SHOWNOACTIVATE);
        UpdateWindow(window_);
        layout();
        if (!renderer_) throw std::runtime_error(error_.empty() ? "OpenGL renderer unavailable" : error_);
        if (dynoVisible_) beginDynoForCurrentEngine();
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
                nextFrame += std::chrono::microseconds(16667);
                const auto now = Clock::now();
                if (now - nextFrame > std::chrono::milliseconds(60)) nextFrame = now;
                if (now < nextFrame) std::this_thread::sleep_until(nextFrame);
            }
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
        case WM_SETFOCUS:
            windowFocused_ = true;
            gamepadResync_ = true;
            return 0;
        case WM_KILLFOCUS:
            windowFocused_ = false;
            for (auto& key : keys_) key = false;
            keyboardInput_.reset();
            gamepad_ = PadState{};
            gamepadEdges_.reset();
            gamepadResync_ = true;
            engineButtonPressed_ = false;
            gearboxButtonPressed_ = false;
            dynoButtonPressed_ = false;
            gaugeButtonPressed_ = false;
            trackButtonPressed_ = false;
            drivelineButtonPressed_ = false;
            assistButtonPressed_ = false;
            if (input_) {
                std::lock_guard lock(input_->mutex);
                input_->keyLeft = input_->keyRight = input_->keyThrottle = input_->keyBrake = false;
                input_->analogThrottle = input_->analogBrake = input_->analogSteer = 0.0;
                input_->handbrake = 0.0;
                input_->clutch = 1.0;
                input_->shiftUp = input_->shiftDown = input_->reset = input_->reverse = false;
                input_->resetKeyboard = true;
            }
            return 0;
        case WM_LBUTTONDOWN: {
            const int mx = static_cast<int>(GET_X_LPARAM(lp));
            const int my = static_cast<int>(GET_Y_LPARAM(lp));
            if (options_.capture.empty() && !finished_) {
                if (mx >= static_cast<int>(engineButtonX) && mx <= static_cast<int>(engineButtonX + engineButtonWidth)
                    && my >= static_cast<int>(engineButtonY) && my <= static_cast<int>(engineButtonY + engineButtonHeight)) {
                    engineButtonPressed_ = true;
                    return 0;
                }
                if (mx >= static_cast<int>(gearboxButtonX) && mx <= static_cast<int>(gearboxButtonX + gearboxButtonWidth)
                    && my >= static_cast<int>(gearboxButtonY) && my <= static_cast<int>(gearboxButtonY + gearboxButtonHeight)) {
                    gearboxButtonPressed_ = true;
                    return 0;
                }
                if (mx >= static_cast<int>(dynoButtonX) && mx <= static_cast<int>(dynoButtonX + dynoButtonWidth)
                    && my >= static_cast<int>(dynoButtonY) && my <= static_cast<int>(dynoButtonY + dynoButtonHeight)) {
                    dynoButtonPressed_ = true;
                    return 0;
                }
                if (mx >= static_cast<int>(gaugeButtonX) && mx <= static_cast<int>(gaugeButtonX + gaugeButtonWidth)
                    && my >= static_cast<int>(gaugeButtonY) && my <= static_cast<int>(gaugeButtonY + gaugeButtonHeight)) {
                    gaugeButtonPressed_ = true;
                    return 0;
                }
                if (mx >= static_cast<int>(trackButtonX) && mx <= static_cast<int>(trackButtonX + trackButtonWidth)
                    && my >= static_cast<int>(trackButtonY) && my <= static_cast<int>(trackButtonY + trackButtonHeight)) {
                    trackButtonPressed_ = true;
                    return 0;
                }
                if (mx >= static_cast<int>(drivelineButtonX) && mx <= static_cast<int>(drivelineButtonX + drivelineButtonWidth)
                    && my >= static_cast<int>(drivelineButtonY) && my <= static_cast<int>(drivelineButtonY + drivelineButtonHeight)) {
                    drivelineButtonPressed_ = true;
                    return 0;
                }
                if (mx >= static_cast<int>(assistButtonX) && mx <= static_cast<int>(assistButtonX + assistButtonWidth)
                    && my >= static_cast<int>(assistButtonY) && my <= static_cast<int>(assistButtonY + assistButtonHeight)) {
                    assistButtonPressed_ = true;
                    return 0;
                }
            }
            engineButtonPressed_ = gearboxButtonPressed_ = dynoButtonPressed_ = gaugeButtonPressed_ = trackButtonPressed_ = drivelineButtonPressed_ = assistButtonPressed_ = false;
            dragging_ = true;
            lastMouseX_ = mx;
            lastMouseY_ = my;
            SetCapture(window);
            return 0;
        }
        case WM_LBUTTONUP: {
            if (engineButtonPressed_ || gearboxButtonPressed_ || dynoButtonPressed_
                || gaugeButtonPressed_ || trackButtonPressed_ || drivelineButtonPressed_
                || assistButtonPressed_) {
                const bool enginePressed = engineButtonPressed_;
                const bool gearboxPressed = gearboxButtonPressed_;
                const bool dynoPressed = dynoButtonPressed_;
                const bool gaugePressed = gaugeButtonPressed_;
                const bool trackPressed = trackButtonPressed_;
                const bool drivelinePressed = drivelineButtonPressed_;
                const bool assistPressed = assistButtonPressed_;
                engineButtonPressed_ = gearboxButtonPressed_ = dynoButtonPressed_
                    = gaugeButtonPressed_ = trackButtonPressed_ = drivelineButtonPressed_
                    = assistButtonPressed_ = false;
                const int mx = static_cast<int>(GET_X_LPARAM(lp));
                const int my = static_cast<int>(GET_Y_LPARAM(lp));
                if (enginePressed
                    && mx >= static_cast<int>(engineButtonX) && mx <= static_cast<int>(engineButtonX + engineButtonWidth)
                    && my >= static_cast<int>(engineButtonY) && my <= static_cast<int>(engineButtonY + engineButtonHeight))
                    openEngineMenu(mx, my);
                else if (gearboxPressed
                    && mx >= static_cast<int>(gearboxButtonX) && mx <= static_cast<int>(gearboxButtonX + gearboxButtonWidth)
                    && my >= static_cast<int>(gearboxButtonY) && my <= static_cast<int>(gearboxButtonY + gearboxButtonHeight))
                    openGearboxMenu(mx, my);
                else if (dynoPressed
                    && mx >= static_cast<int>(dynoButtonX) && mx <= static_cast<int>(dynoButtonX + dynoButtonWidth)
                    && my >= static_cast<int>(dynoButtonY) && my <= static_cast<int>(dynoButtonY + dynoButtonHeight))
                    toggleDyno();
                else if (gaugePressed
                    && mx >= static_cast<int>(gaugeButtonX) && mx <= static_cast<int>(gaugeButtonX + gaugeButtonWidth)
                    && my >= static_cast<int>(gaugeButtonY) && my <= static_cast<int>(gaugeButtonY + gaugeButtonHeight))
                    toggleGauges();
                else if (trackPressed
                    && mx >= static_cast<int>(trackButtonX) && mx <= static_cast<int>(trackButtonX + trackButtonWidth)
                    && my >= static_cast<int>(trackButtonY) && my <= static_cast<int>(trackButtonY + trackButtonHeight))
                    openTrackMenu(mx, my);
                else if (drivelinePressed
                    && mx >= static_cast<int>(drivelineButtonX) && mx <= static_cast<int>(drivelineButtonX + drivelineButtonWidth)
                    && my >= static_cast<int>(drivelineButtonY) && my <= static_cast<int>(drivelineButtonY + drivelineButtonHeight))
                    openDrivelineMenu(mx, my);
                else if (assistPressed
                    && mx >= static_cast<int>(assistButtonX) && mx <= static_cast<int>(assistButtonX + assistButtonWidth)
                    && my >= static_cast<int>(assistButtonY) && my <= static_cast<int>(assistButtonY + assistButtonHeight))
                    openAssistMenu(mx, my);
                return 0;
            }
            dragging_ = false;
            ReleaseCapture();
            return 0;
        }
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
                const TrackId trackId = (trackChoice_ >= 0 && trackChoice_ < static_cast<int>(trackPresets.size()))
                    ? trackPresets[static_cast<std::size_t>(trackChoice_)].id : TrackId::oval;
                renderer_ = std::make_unique<Renderer>(window_, trackConfig_, vehicleConfig_, trackId, options_.quality);
                if (!ghost_.samples.empty()) renderer_->setGhost(ghost_);
                renderer_->setEngineChoiceLabel(engineChoiceName_);
                renderer_->setTrackChoiceLabel(trackChoiceName_);
                renderer_->setDrivelineChoiceLabel(std::string(driveLayoutLabel(drivePreset_.driveline.layout)));
                renderer_->setGearboxChoice(options_.gearbox);
                renderer_->setAssists(options_.assists);
                renderer_->setDynoVisible(dynoVisible_);
                renderer_->setGaugesVisible(gaugesVisible_);
                renderer_->setDynoView(dynoView_);
                renderer_->resize(width_, height_);
                // Warm up shader pipelines, cached car meshes and GL render targets
                // before the paced loop starts so the first measured frame has no
                // driver JIT/pipeline spike.
                FrameState warm;
                warm.surface.normalZ = 1.0;
                if (output_) {
                    std::lock_guard lock(output_->mutex);
                    if (output_->visual.valid) warm.visual = output_->visual;
                }
                renderer_->draw(warm, camera_, 0.0);
                glFinish();
                renderer_->resetGpuStats();
            } catch (const std::exception& cause) {
                error_ = cause.what();
            }
        }
    }

    void startEngineSession() {
        worker_.reset();
        player_.reset();
        audio_.reset();
        input_ = std::make_shared<SharedInput>();
        input_->assists = options_.assists;
        output_ = std::make_shared<SharedOutput>();
        audio_ = std::make_unique<AudioQueue>();
        worker_ = std::make_unique<Worker>(options_, drivePreset_, *audio_, input_, output_);
        if (renderer_) renderer_->setAssists(options_.assists);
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
        frame_ = FrameState{};
        frame_.visual.layout = drivePreset_.driveline.layout;
        error_.clear();
        keys_.fill(false);
        keyboardInput_.reset();
        gamepad_ = PadState{};
        gamepadEdges_.reset();
        gamepadResync_ = true;
        windowFocused_ = true;
        keyboardShiftRequests_ = 0;
        keyboardShiftsBlocked_ = 0;
        lastShiftGate_ = ShiftGateResult::allowed;
        syncInput();
    }

    void stopDynoWorker() {
        if (dynoWorker_.joinable()) {
            dynoCancel_.store(true, std::memory_order_relaxed);
            dynoWorker_.request_stop();
            dynoWorker_.join();
        }
    }

    void pollDyno() {
        std::lock_guard lock(dynoMutex_);
        if (dynoShared_.key.empty() || dynoView_.key != dynoShared_.key) return;
        auto& view = dynoView_;
        const auto& shared = dynoShared_;
        view.engineId = shared.curve.engineId;
        view.engineLabel = shared.curve.engineLabel;
        view.idleRpm = shared.curve.idleRpm;
        view.limitRpm = shared.curve.limitRpm;
        view.points = shared.curve.points;
        view.progress = shared.curve.progress;
        view.complete = shared.complete;
        view.computing = shared.computing;
        view.valid = true;
        view.error = !shared.error.empty();
        if (shared.complete && !shared.cached) {
            dynoCache_[shared.key] = shared.curve;
            dynoCacheFromDisk_[shared.key] = false;
            dynoShared_.cached = true;
        }
    }

    void beginDynoForCurrentEngine() {
        if (options_.config.empty()) return;
        const std::string key = options_.config.generic_string();
        if (dynoView_.key == key && (dynoView_.complete || dynoView_.computing)) return;
        stopDynoWorker();
        auto applyCompleteCurve = [&](const DynoCurve& curve) {
            dynoView_ = DynoView{};
            dynoView_.key = key;
            dynoView_.engineId = curve.engineId;
            dynoView_.engineLabel = curve.engineLabel;
            dynoView_.idleRpm = curve.idleRpm;
            dynoView_.limitRpm = curve.limitRpm;
            dynoView_.points = curve.points;
            dynoView_.progress = 1.0;
            dynoView_.complete = true;
            dynoView_.computing = false;
            dynoView_.valid = true;
            if (renderer_) renderer_->setDynoView(dynoView_);
        };
        const auto cachedCurve = dynoCache_.find(key);
        if (cachedCurve != dynoCache_.end()) {
            const auto source = dynoCacheFromDisk_.find(key);
            dynoFromCache_ = source == dynoCacheFromDisk_.end() ? true : source->second;
            dynoThreadsUsed_ = 0;
            dynoEfficiencyCores_ = false;
            applyCompleteCurve(cachedCurve->second);
            return;
        }
        EngineConfig cfg;
        try {
            cfg = loadConfig(options_.config);
        } catch (const std::exception& cause) {
            dynoView_ = DynoView{};
            dynoView_.key = key;
            dynoView_.engineId = engineChoiceId_;
            dynoView_.engineLabel = engineChoiceName_;
            dynoView_.error = true;
            {
                std::lock_guard lock(dynoMutex_);
                dynoShared_ = DynoSharedState{};
                dynoShared_.key = key;
                dynoShared_.curve.engineId = engineChoiceId_;
                dynoShared_.curve.engineLabel = engineChoiceName_;
                dynoShared_.error = cause.what();
            }
            if (renderer_) renderer_->setDynoView(dynoView_);
            return;
        }
        // Reuse the precomputed curve cache when the engine configuration
        // fingerprint matches; otherwise compute in the background.
        const std::array<std::filesystem::path, 3> cacheCandidates{{
            options_.config.parent_path() / "dyno-curves.csv",
            executablePath_.parent_path() / "configs" / "dyno-curves.csv",
            std::filesystem::path("configs") / "dyno-curves.csv",
        }};
        for (const auto& candidate : cacheCandidates) {
            std::error_code ec;
            if (!std::filesystem::is_regular_file(candidate, ec)) continue;
            std::ifstream input(candidate, std::ios::binary);
            if (!input) continue;
            std::ostringstream buffer;
            buffer << input.rdbuf();
            DynoCurve cacheCurve;
            if (!parseDynoCurveCache(buffer.str(), engineChoiceId_, cfg, cacheCurve)) continue;
            cacheCurve.engineLabel = engineChoiceName_;
            dynoCache_[key] = cacheCurve;
            dynoCacheFromDisk_[key] = true;
            dynoFromCache_ = true;
            dynoThreadsUsed_ = 0;
            dynoEfficiencyCores_ = false;
            applyCompleteCurve(cacheCurve);
            return;
        }
        dynoFromCache_ = false;
        const unsigned available = defaultWorkerCount();
        const std::uintptr_t efficiencyMask = efficiencyCoreAffinityMask();
        const unsigned efficiencyThreads = efficiencyMask
            ? static_cast<unsigned>(std::popcount(efficiencyMask)) : 0u;
        unsigned threads = options_.dynoThreads;
        if (threads == 0) {
            if (efficiencyThreads > 0) threads = std::min(4u, efficiencyThreads);
            else threads = std::clamp(available >= 4u ? 2u : available, 1u, 2u);
        }
        const std::uintptr_t dynoAffinity = efficiencyThreads > 0 ? efficiencyMask : 0;
        dynoThreadsUsed_ = threads;
        dynoEfficiencyCores_ = dynoAffinity != 0;
        dynoView_ = DynoView{};
        dynoView_.key = key;
        dynoView_.engineId = engineChoiceId_;
        dynoView_.engineLabel = engineChoiceName_;
        dynoView_.idleRpm = cfg.idleRpm;
        dynoView_.limitRpm = cfg.limitRpm;
        dynoView_.computing = true;
        dynoView_.valid = true;
        {
            std::lock_guard lock(dynoMutex_);
            dynoShared_ = DynoSharedState{};
            dynoShared_.key = key;
            dynoShared_.curve.engineId = engineChoiceId_;
            dynoShared_.curve.engineLabel = engineChoiceName_;
            dynoShared_.curve.idleRpm = cfg.idleRpm;
            dynoShared_.curve.limitRpm = cfg.limitRpm;
            dynoShared_.computing = true;
        }
        if (renderer_) renderer_->setDynoView(dynoView_);
        dynoCancel_.store(false, std::memory_order_relaxed);
        const std::string engineId = engineChoiceId_;
        const std::string engineLabel = engineChoiceName_;
        dynoWorker_ = std::jthread([this, cfg = std::move(cfg), key, engineId, engineLabel, threads,
                                    dynoAffinity](std::stop_token) {
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
            try {
                DynoCurveOptions curveOptions;
                curveOptions.threads = threads;
                curveOptions.affinityMask = dynoAffinity;
                auto curve = computeDynoCurve(cfg, engineId, engineLabel, curveOptions, &dynoCancel_,
                    [this, key](const DynoCurveProgress& progress) {
                        std::lock_guard lock(dynoMutex_);
                        if (dynoShared_.key != key) return;
                        dynoShared_.curve.points = progress.points;
                        dynoShared_.curve.progress = progress.progress;
                        dynoShared_.curve.complete = progress.complete;
                        dynoShared_.computing = !progress.complete;
                    });
                std::lock_guard lock(dynoMutex_);
                if (dynoShared_.key == key) {
                    dynoShared_.curve = std::move(curve);
                    dynoShared_.computing = false;
                    dynoShared_.complete = dynoShared_.curve.complete;
                    dynoShared_.cached = false;
                }
            } catch (const std::exception& cause) {
                std::lock_guard lock(dynoMutex_);
                if (dynoShared_.key == key) {
                    dynoShared_.computing = false;
                    dynoShared_.complete = false;
                    dynoShared_.error = cause.what();
                }
            }
        });
    }

    void toggleDyno() {
        if (finished_) return;
        dynoVisible_ = !dynoVisible_;
        if (renderer_) renderer_->setDynoVisible(dynoVisible_);
        if (dynoVisible_) {
            beginDynoForCurrentEngine();
            if (renderer_) renderer_->setDynoView(dynoView_);
        }
    }

    void toggleGauges() {
        if (finished_) return;
        gaugesVisible_ = !gaugesVisible_;
        if (renderer_) renderer_->setGaugesVisible(gaugesVisible_);
    }

    void chooseEngine(int index) {
        if (!options_.capture.empty() || finished_) return;
        if (index < 0 || index >= static_cast<int>(enginePresets.size())) return;
        const auto& preset = enginePresets[static_cast<std::size_t>(index)];
        std::filesystem::path nextConfig;
        try {
            nextConfig = engineConfigPath(executablePath_, preset.id);
        } catch (const std::exception& cause) {
            error_ = cause.what();
            return;
        }
        engineChoice_ = index;
        engineChoiceId_ = std::string(preset.id);
        engineChoiceName_ = std::string(preset.label);
        options_.engine = std::string(preset.id);
        options_.config = std::move(nextConfig);
        startEngineSession();
        if (renderer_) {
            renderer_->resetEngineVisual();
            renderer_->setEngineChoiceLabel(engineChoiceName_);
        }
        if (dynoVisible_) beginDynoForCurrentEngine();
    }

    void cycleEngine() {
        if (!options_.capture.empty() || finished_) return;
        chooseEngine((engineChoice_ + 1) % static_cast<int>(enginePresets.size()));
    }

    void chooseGearbox(int index) {
        if (!options_.capture.empty() || finished_) return;
        if (index < 0 || index >= static_cast<int>(gearboxPresets.size())) return;
        const auto& preset = gearboxPresets[static_cast<std::size_t>(index)];
        options_.gearbox = preset.type;
        options_.gearboxExplicit = true;
        gearboxChoice_ = index;
        startEngineSession();
        if (renderer_) {
            renderer_->resetEngineVisual();
            renderer_->setGearboxChoice(options_.gearbox);
        }
    }

    void cycleGearbox() {
        if (!options_.capture.empty() || finished_) return;
        chooseGearbox((gearboxChoice_ + 1) % static_cast<int>(gearboxPresets.size()));
    }

    int currentDriveLayoutIndex() const {
        for (std::size_t i = 0; i < driveLayoutPresets.size(); ++i)
            if (driveLayoutPresets[i].layout == drivePreset_.driveline.layout) return static_cast<int>(i);
        return 0;
    }

    void chooseDriveLayout(int index) {
        if (!options_.capture.empty() || finished_) return;
        if (index < 0 || index >= static_cast<int>(driveLayoutPresets.size())) return;
        const auto& preset = driveLayoutPresets[static_cast<std::size_t>(index)];
        try {
            DrivePreset next = drivePreset_;
            applyDriveLayout(next, preset.layout);
            drivePreset_ = std::move(next);
        } catch (const std::exception& cause) {
            error_ = cause.what();
            return;
        }
        options_.driveline = preset.layout;
        options_.drivelineExplicit = true;
        startEngineSession();
        if (renderer_) {
            renderer_->resetEngineVisual();
            renderer_->setDrivelineChoiceLabel(std::string(preset.label));
        }
    }

    void cycleDriveLayout() {
        if (!options_.capture.empty() || finished_) return;
        chooseDriveLayout((currentDriveLayoutIndex() + 1) % static_cast<int>(driveLayoutPresets.size()));
    }

    void openDrivelineMenu(int clientX, int clientY) {
        if (!options_.capture.empty() || finished_) return;
        HMENU menu = CreatePopupMenu();
        if (!menu) return;
        const int current = currentDriveLayoutIndex();
        for (std::size_t i = 0; i < driveLayoutPresets.size(); ++i) {
            const auto& preset = driveLayoutPresets[i];
            const std::wstring name(preset.label.begin(), preset.label.end());
            const UINT flags = MF_STRING | (static_cast<int>(i) == current ? MF_CHECKED : 0);
            AppendMenuW(menu, flags, static_cast<UINT>(i + 1), name.c_str());
        }
        POINT at{clientX, clientY};
        ClientToScreen(window_, &at);
        SetForegroundWindow(window_);
        const int chosen = TrackPopupMenu(menu, TPM_RETURNCMD | TPM_NONOTIFY, at.x, at.y, 0, window_, nullptr);
        DestroyMenu(menu);
        if (chosen > 0) chooseDriveLayout(chosen - 1);
    }

    // Live assist toggles: update the configured state, notify the renderer for
    // immediate HUD feedback and hand the new state to the worker through
    // SharedInput without restarting the DriveSession.
    void applyLiveAssists() {
        drivePreset_.steering.yawRateAssist = options_.assists.steeringYawRateAssist;
        if (input_) {
            std::lock_guard lock(input_->mutex);
            input_->assists = options_.assists;
            input_->assistsDirty = true;
        }
        if (renderer_) renderer_->setAssists(options_.assists);
    }

    void toggleAssist(int index) {
        if (finished_) return;
        if (index < 0 || index >= static_cast<int>(driveAssistPresets.size())) return;
        const auto& info = driveAssistPresets[static_cast<std::size_t>(index)];
        const bool currentlyEnabled = driveAssistEnabled(options_.assists, info.assist);
        setDriveAssistEnabled(options_.assists, info.assist, !currentlyEnabled);
        applyLiveAssists();
    }

    void openAssistMenu(int clientX, int clientY) {
        if (!options_.capture.empty() || finished_) return;
        HMENU menu = CreatePopupMenu();
        if (!menu) return;
        for (std::size_t i = 0; i < driveAssistPresets.size(); ++i) {
            const auto& info = driveAssistPresets[i];
            std::wstring name(info.label.begin(), info.label.end());
            if (info.assist == DriveAssist::steeringYawRateAssist) name += L" (FEEDFORWARD ON)";
            const UINT flags = MF_STRING
                | (driveAssistEnabled(options_.assists, info.assist) ? MF_CHECKED : MF_UNCHECKED);
            AppendMenuW(menu, flags, static_cast<UINT>(i + 1), name.c_str());
        }
        POINT at{clientX, clientY};
        ClientToScreen(window_, &at);
        SetForegroundWindow(window_);
        const int chosen = TrackPopupMenu(menu, TPM_RETURNCMD | TPM_NONOTIFY, at.x, at.y, 0, window_, nullptr);
        DestroyMenu(menu);
        if (chosen > 0) toggleAssist(chosen - 1);
    }

    void chooseTrack(int index) {
        if (!options_.capture.empty() || finished_) return;
        if (index < 0 || index >= static_cast<int>(trackPresets.size())) return;
        const auto& preset = trackPresets[static_cast<std::size_t>(index)];
        try {
            DrivePreset next = drivePreset_;
            applyTrackPreset(next, executablePath_, preset.id);
            auto nextTrack = std::make_unique<Track>(next.track);
            drivePreset_ = std::move(next);
            trackConfig_ = drivePreset_.track;
            track_ = std::move(nextTrack);
            trackLength_ = track_->length();
        } catch (const std::exception& cause) {
            error_ = cause.what();
            return;
        }
        trackChoice_ = index;
        trackChoiceId_ = std::string(preset.idName);
        trackChoiceName_ = std::string(preset.label);
        options_.track = preset.id;
        options_.trackExplicit = true;
        // A ghost belongs to the previous circuit; start the new track clean.
        options_.ghost.clear();
        ghost_ = LapGhost{};
        if (renderer_) {
            renderer_->rebuildTrack(trackConfig_, preset.id);
            renderer_->clearGhost();
            renderer_->setTrackChoiceLabel(trackChoiceName_);
        }
        startEngineSession();
    }

    void cycleTrack() {
        if (!options_.capture.empty() || finished_) return;
        chooseTrack((trackChoice_ + 1) % static_cast<int>(trackPresets.size()));
    }

    void openTrackMenu(int clientX, int clientY) {
        if (!options_.capture.empty() || finished_) return;
        HMENU menu = CreatePopupMenu();
        if (!menu) return;
        for (std::size_t i = 0; i < trackPresets.size(); ++i) {
            const auto& preset = trackPresets[i];
            const std::wstring name(preset.label.begin(), preset.label.end());
            const UINT flags = MF_STRING | (static_cast<int>(i) == trackChoice_ ? MF_CHECKED : 0);
            AppendMenuW(menu, flags, static_cast<UINT>(i + 1), name.c_str());
        }
        POINT at{clientX, clientY};
        ClientToScreen(window_, &at);
        SetForegroundWindow(window_);
        const int chosen = TrackPopupMenu(menu, TPM_RETURNCMD | TPM_NONOTIFY, at.x, at.y, 0, window_, nullptr);
        DestroyMenu(menu);
        if (chosen > 0) chooseTrack(chosen - 1);
    }

    void openGearboxMenu(int clientX, int clientY) {
        if (!options_.capture.empty() || finished_) return;
        HMENU menu = CreatePopupMenu();
        if (!menu) return;
        for (std::size_t i = 0; i < gearboxPresets.size(); ++i) {
            const auto& preset = gearboxPresets[i];
            const std::wstring name(preset.label.begin(), preset.label.end());
            const UINT flags = MF_STRING | (static_cast<int>(i) == gearboxChoice_ ? MF_CHECKED : 0);
            AppendMenuW(menu, flags, static_cast<UINT>(i + 1), name.c_str());
        }
        POINT at{clientX, clientY};
        ClientToScreen(window_, &at);
        SetForegroundWindow(window_);
        const int chosen = TrackPopupMenu(menu, TPM_RETURNCMD | TPM_NONOTIFY, at.x, at.y, 0, window_, nullptr);
        DestroyMenu(menu);
        if (chosen > 0) chooseGearbox(chosen - 1);
    }

    void openEngineMenu(int clientX, int clientY) {
        if (!options_.capture.empty() || finished_) return;
        HMENU menu = CreatePopupMenu();
        if (!menu) return;
        for (std::size_t i = 0; i < enginePresets.size(); ++i) {
            const auto& preset = enginePresets[i];
            const std::wstring name(preset.label.begin(), preset.label.end());
            const UINT flags = MF_STRING | (static_cast<int>(i) == engineChoice_ ? MF_CHECKED : 0);
            AppendMenuW(menu, flags, static_cast<UINT>(i + 1), name.c_str());
        }
        POINT at{clientX, clientY};
        ClientToScreen(window_, &at);
        SetForegroundWindow(window_);
        const int chosen = TrackPopupMenu(menu, TPM_RETURNCMD | TPM_NONOTIFY, at.x, at.y, 0, window_, nullptr);
        DestroyMenu(menu);
        if (chosen > 0) chooseEngine(chosen - 1);
    }

    void keyDown(int key, bool first) {
        if (key < 0 || key >= static_cast<int>(keys_.size())) return;
        if (first && key == VK_F1) {
            keys_[static_cast<std::size_t>(key)] = false;
            cycleEngine();
            return;
        }
        if (first && key == VK_F2) {
            keys_[static_cast<std::size_t>(key)] = false;
            cycleGearbox();
            return;
        }
        if (first && key == VK_F3) {
            keys_[static_cast<std::size_t>(key)] = false;
            cycleTrack();
            return;
        }
        if (first && key == VK_F4) {
            keys_[static_cast<std::size_t>(key)] = false;
            cycleDriveLayout();
            return;
        }
        if (first && key == VK_F5) {
            keys_[static_cast<std::size_t>(key)] = false;
            openAssistMenu(static_cast<int>(assistButtonX),
                           static_cast<int>(assistButtonY + assistButtonHeight));
            return;
        }
        if (first && (keys_[VK_CONTROL] || (GetKeyState(VK_CONTROL) & 0x8000))
            && key >= '1' && key <= '6') {
            keys_[static_cast<std::size_t>(key)] = false;
            toggleAssist(key - '1');
            return;
        }
        if (first && key == 'G') {
            keys_[static_cast<std::size_t>(key)] = false;
            toggleDyno();
            return;
        }
        if (first && key == 'H') {
            keys_[static_cast<std::size_t>(key)] = false;
            toggleGauges();
            return;
        }
        if (key == VK_SHIFT || key == VK_LSHIFT || key == VK_RSHIFT) {
            keys_[VK_SHIFT] = keys_[VK_LSHIFT] = keys_[VK_RSHIFT] = true;
        } else {
            keys_[static_cast<std::size_t>(key)] = true;
        }
        if (first) {
            syncInput(); // update the clutch level before dispatching a simultaneous shift pulse
            if (key == 'E') requestShift(true);
            if (key == 'Q') requestShift(false);
            {
                std::lock_guard lock(input_->mutex);
                if (key == 'R') input_->reverse = true;
                if (key == VK_BACK) input_->reset = true;
            }
            if (key == 'V') camera_.mode = (camera_.mode + 1) % 4;
            if (key >= '1' && key <= '4') camera_.mode = key - '1';
            if (key == VK_ESCAPE) PostMessageW(window_, WM_CLOSE, 0, 0);
        }
        syncInput();
    }
    void requestShift(bool shiftUp) {
        if (!input_) return;
        ++keyboardShiftRequests_;
        const ShiftGateResult gate = evaluateKeyboardShiftGate(
            drivePreset_.driveline, drivePreset_.vehicle.tire.radius,
            frame_.visual.limitRpm, frame_.gear, shiftUp, frame_.telemetry.speed);
        lastShiftGate_ = gate;
        if (gate != ShiftGateResult::allowed) {
            ++keyboardShiftsBlocked_;
            return;
        }
        std::lock_guard lock(input_->mutex);
        if (shiftUp) input_->shiftUp = true;
        else input_->shiftDown = true;
    }
    void keyUp(int key) {
        if (key == VK_SHIFT || key == VK_LSHIFT || key == VK_RSHIFT) {
            keys_[VK_SHIFT] = keys_[VK_LSHIFT] = keys_[VK_RSHIFT] = false;
        } else if (key >= 0 && key < static_cast<int>(keys_.size())) {
            keys_[static_cast<std::size_t>(key)] = false;
        }
        syncInput();
    }
    bool keyPressed(std::initializer_list<int> codes) const {
        for (int code : codes)
            if (code >= 0 && code < static_cast<int>(keys_.size()) && keys_[static_cast<std::size_t>(code)]) return true;
        return false;
    }

    void pollGamepad() {
        gamepad_ = PadState{};
        if (!xinputLoaded_) {
            xinputLoaded_ = true;
            xinputModule_ = LoadLibraryW(L"xinput1_4.dll");
            if (!xinputModule_) xinputModule_ = LoadLibraryW(L"xinput1_3.dll");
            if (xinputModule_) {
                xinputGetState_ = reinterpret_cast<XInputGetStateFn>(GetProcAddress(xinputModule_, "XInputGetState"));
            }
        }
        if (!xinputGetState_ || !windowFocused_) return;
        XInputState state{};
        if (xinputGetState_(0, &state) != 0) return;
        const GamepadRawState raw{
            state.Gamepad.sThumbLX,
            state.Gamepad.sThumbLY,
            state.Gamepad.bLeftTrigger,
            state.Gamepad.bRightTrigger,
            state.Gamepad.wButtons,
        };
        const GamepadMapping mapping = mapGamepadState(raw);
        gamepad_.throttle = mapping.throttle;
        gamepad_.brake = mapping.brake;
        gamepad_.steer = mapping.steer;
        gamepad_.handbrake = mapping.handbrake;
        gamepad_.clutch = mapping.clutch;
        if (gamepadResync_) {
            gamepadEdges_.synchronize(mapping);
            gamepadResync_ = false;
            return;
        }
        const auto events = gamepadEdges_.update(mapping);
        if (events.shiftUp) requestShift(true);
        if (events.shiftDown) requestShift(false);
        if (events.reset) {
            std::lock_guard lock(input_->mutex);
            input_->reset = true;
        }
        if (events.reverse) {
            std::lock_guard lock(input_->mutex);
            input_->reverse = true;
        }
    }

    void syncInput() {
        if (!input_) return;
        pollGamepad();
        const bool keyHandbrake = keyPressed({VK_SPACE});
        const bool clutchHeld = keyPressed({VK_SHIFT, VK_LSHIFT, VK_RSHIFT}) || gamepad_.clutch;
        const bool keyLeft = keyPressed({'A', VK_LEFT});
        const bool keyRight = keyPressed({'D', VK_RIGHT});
        const bool keyThrottle = keyPressed({'W', VK_UP});
        const bool keyBrake = keyPressed({'S', VK_DOWN});
        std::lock_guard lock(input_->mutex);
        input_->analogThrottle = static_cast<double>(gamepad_.throttle);
        input_->analogBrake = static_cast<double>(gamepad_.brake);
        input_->analogSteer = static_cast<double>(gamepad_.steer);
        input_->keyLeft = keyLeft;
        input_->keyRight = keyRight;
        input_->keyThrottle = keyThrottle;
        input_->keyBrake = keyBrake;
        input_->handbrake = std::max(keyHandbrake ? 1.0 : 0.0, static_cast<double>(gamepad_.handbrake));
        input_->clutch = clutchHeld ? 0.0 : 1.0;
    }

    void tick() {
        ++frameCounter_;
        const auto now = Clock::now();
        const double realDt = std::chrono::duration<double>(now - lastTick_).count();
        lastTick_ = now;
        // Shape digital keyboard keys in physical time: rate-limited steering
        // with faster opposite-lock unwind, plus progressive throttle/brake
        // ramps that still reach full scale when held. Analog gamepad/wheel
        // axes bypass this filter and remain direct in syncInput().
        const KeyboardInputRaw keyboardRaw{
            keyPressed({'A', VK_LEFT}),
            keyPressed({'D', VK_RIGHT}),
            keyPressed({'W', VK_UP}),
            keyPressed({'S', VK_DOWN}),
        };
        keyboardInput_.update(keyboardRaw, std::isfinite(realDt) ? std::max(0.0, realDt) : 0.0);
        frameTimes_[frameTimeIndex_] = realDt;
        frameTimeIndex_ = (frameTimeIndex_ + 1) % frameTimes_.size();
        frameTimeCount_ = std::min(frameTimeCount_ + 1, static_cast<int>(frameTimes_.size()));
        {
            std::array<double, 240> sorted = frameTimes_;
            std::sort(sorted.begin(), sorted.begin() + frameTimeCount_);
            double sum = 0.0;
            for (int i = 0; i < frameTimeCount_; ++i) sum += sorted[static_cast<std::size_t>(i)];
            const double average = sum / std::max(1, frameTimeCount_);
            const int p99Index = std::min(frameTimeCount_ - 1,
                std::max(0, static_cast<int>(0.99 * static_cast<double>(frameTimeCount_ - 1))));
            fpsAvg_ = average > 1e-9 ? 1.0 / average : 0.0;
            frame_.fps = fpsAvg_;
            frame_.frameMsAvg = average * 1000.0;
            frame_.frameMsMax = sorted[static_cast<std::size_t>(frameTimeCount_ - 1)] * 1000.0;
            frame_.frameMsP99 = sorted[static_cast<std::size_t>(p99Index)] * 1000.0;
        }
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
                    pollDyno();
                    stopDynoWorker();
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
                frame_.operating = output_->operating;
                frame_.driveline = output_->driveline;
                frame_.visual = output_->visual;
                frame_.gear = output_->gear;
                frame_.totalRatio = output_->totalRatio;
                frame_.throughput = output_->throughput;
                frame_.publishTime = output_->publishTime;
                frame_.ready = true;
                frame_.surface = track_->surface(frame_.vehicle.x, frame_.vehicle.y);
            }
        }
        frame_.error = error_;
        if (player_) {
            frame_.audioLatencyMs = player_->latencyMs();
            frame_.audioUnderruns = player_->underruns();
            frame_.audioDrains = player_->queueDrains();
        }
        pollDyno();
        if (renderer_) {
            renderer_->setDynoVisible(dynoVisible_);
            renderer_->setGaugesVisible(gaugesVisible_);
            renderer_->setDynoView(dynoView_);
        }
        renderFrame(realDt);
        if (renderer_) renderer_->swapBuffers();
    }

    static FrameState extrapolateVisual(FrameState frame, double dt) {
        if (!(dt > 0.0)) return frame;
        auto& vehicle = frame.vehicle;
        const Vec3 worldVelocity = vehicle.orientation.rotate({vehicle.vx, vehicle.vy, vehicle.vz});
        vehicle.x += worldVelocity.x * dt;
        vehicle.y += worldVelocity.y * dt;
        vehicle.z += worldVelocity.z * dt;
        const Quat omega{0.0, vehicle.rollRate, vehicle.pitchRate, vehicle.yawRate};
        vehicle.orientation = (vehicle.orientation + (vehicle.orientation * omega) * (0.5 * dt)).normalized();
        const auto& q = vehicle.orientation;
        vehicle.roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
        vehicle.pitch = std::asin(std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
        vehicle.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        for (int i = 0; i < 4; ++i) {
            const auto index = static_cast<std::size_t>(i);
            vehicle.wheelHeight[index] += vehicle.wheelVerticalVelocity[index] * dt;
        }
        frame.engine.angle += frame.engine.omega * dt;
        return frame;
    }

    void renderFrame(double dt) {
        if (!renderer_) return;
        const auto now = Clock::now();
        double visualDt = 0.0;
        if (frame_.ready && frame_.publishTime.time_since_epoch().count() != 0) {
            visualDt = std::clamp(std::chrono::duration<double>(now - frame_.publishTime).count(), 0.0, 0.035);
        }
        const FrameState visual = extrapolateVisual(frame_, visualDt);
        if(options_.autopilot&&!options_.capture.empty()) {
            camera_=CameraSettings{};
            camera_.mode=options_.camera;
        }
        const auto begin = Clock::now();
        renderer_->draw(visual, camera_, dt);
        const double renderMs = std::chrono::duration<double>(Clock::now() - begin).count() * 1000.0;
        ++renderSampleCount_;
        renderMsSum_ += renderMs;
        renderMsMax_ = std::max(renderMsMax_, renderMs);
        frame_.renderMsAvg = renderMsSum_ / static_cast<double>(std::max<std::uint64_t>(1, renderSampleCount_));
        frame_.renderMsMax = renderMsMax_;
    }

    void finish() {
        if (finished_) return;
        finished_ = true;
        pollDyno();
        stopDynoWorker();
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
        const DynoCurveStat dynoStats = dynoStatsFromPoints(dynoView_.points);
        const double gaugeLimitRpm = frame_.visual.limitRpm > 100.0 ? frame_.visual.limitRpm : 8250.0;
        const double gaugeIdleRpm = frame_.visual.idleRpm > 0.0 ? frame_.visual.idleRpm : 850.0;
        const double gaugeWarningRpm = tachometerWarningRpm(gaugeLimitRpm);
        const bool gaugeWarning = tachometerWarningActive(frame_.telemetry.rpm, gaugeLimitRpm);
        const bool gaugeLimiterActive = frame_.engine.limiter || frame_.telemetry.rpm >= gaugeLimitRpm;
        out << std::setprecision(9)
            << "scenario=drive3d autopilot=" << (options_.autopilot ? 1 : 0)
            << "\nengine_preset=" << engineChoiceId_
            << "\ngearbox=" << gearboxId(options_.gearbox)
            << "\ndriveline_layout=" << driveLayoutId(drivePreset_.driveline.layout)
            << "\ntrack=" << trackChoiceId_
            << "\ntrack_length_m=" << trackLength_
            << "\nbackend=opengl\nthreads=" << options_.threads
            << "\nsimulated_s=" << frame_.telemetry.time
            << "\nspeed_kmh=" << frame_.telemetry.speedKmh
            << "\nrpm=" << frame_.telemetry.rpm
            << "\ngear=" << frame_.telemetry.gear
            << "\nclutch=" << frame_.telemetry.clutch
            << "\nthrottle=" << frame_.telemetry.throttle
            << "\nbrake=" << frame_.telemetry.brake
            << "\nsteer=" << frame_.telemetry.steer
            << "\nx_m=" << frame_.vehicle.x
            << "\ny_m=" << frame_.vehicle.y
            << "\nyaw_deg=" << frame_.vehicle.yaw / degrees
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
            << "\nsteer_angle_deg=" << frame_.telemetry.steeringAngle / degrees
            << "\nwheel_steer_fl_deg=" << frame_.telemetry.wheelSteerAngle[0] / degrees
            << "\nwheel_steer_fr_deg=" << frame_.telemetry.wheelSteerAngle[1] / degrees
            << "\nwheel_steer_rl_deg=" << frame_.telemetry.wheelSteerAngle[2] / degrees
            << "\nwheel_steer_rr_deg=" << frame_.telemetry.wheelSteerAngle[3] / degrees
            << "\nlateral_m_s2=" << frame_.telemetry.lateralAcceleration
            << "\nlateral_limit_m_s2=" << frame_.telemetry.lateralLimit
            << "\nfront_slip_deg=" << frame_.telemetry.frontSlipAngle / degrees
            << "\nsteering_mode=" << (drivePreset_.steering.raw ? "raw" : "assisted")
            << "\nsteering_grip_margin=" << drivePreset_.steering.gripMargin
            << "\nsteering_assist_limit_m_s2=" << drivePreset_.steering.assistLimit
            << "\nsteering_yaw_rate_assist=" << (drivePreset_.steering.yawRateAssist ? 1 : 0)
            << "\nsteering_understeer_gradient=" << drivePreset_.steering.understeerGradient
            << "\nsteering_smoothing_s=" << drivePreset_.steering.smoothing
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
            << "\nfps_1pct_low=" << (frame_.frameMsP99 > 1e-6 ? 1000.0 / frame_.frameMsP99 : 0.0)
            << "\nframe_ms_avg=" << frame_.frameMsAvg
            << "\nframe_ms_p99=" << frame_.frameMsP99
            << "\nframe_ms_max=" << frame_.frameMsMax
            << "\nrender_cpu_ms_avg=" << frame_.renderMsAvg
            << "\nrender_cpu_ms_max=" << frame_.renderMsMax
            << "\nvisual_header_clearance_m=" << (renderer_ ? renderer_->headerClearance : 0.0)
            << "\nvisual_header_min_bend_radius_m=" << (renderer_ ? renderer_->headerBendRadius : 0.0)
            << "\nvisual_header_collectors=" << (renderer_ ? renderer_->visualCollectorCount : 0)
            << "\nvisual_header_primaries=" << (renderer_ ? renderer_->visualPrimaryCount : 0)
            << "\nvisual_wheel_center_error_m=" << (renderer_ ? renderer_->wheelCenterError : 0.0)
            << "\nvisual_wheel_steer_error_deg=" << (renderer_ ? renderer_->wheelSteerError/degrees : 0.0)
            << "\nvisual_wheel_camber_error_deg=" << (renderer_ ? renderer_->wheelCamberError/degrees : 0.0)
            << "\nprofile_build_ms=" << (renderer_ ? renderer_->profileBuildMs : 0.0)
            << "\nprofile_shadow_ms=" << (renderer_ ? renderer_->profileShadowMs : 0.0)
            << "\nprofile_scene_ms=" << (renderer_ ? renderer_->profileSceneMs : 0.0)
            << "\nprofile_post_ms=" << (renderer_ ? renderer_->profilePostMs : 0.0)
            << "\nprofile_ssao_ms=" << (renderer_ ? renderer_->profileSsaoMs() : 0.0)
            << "\nprofile_bloom_ms=" << (renderer_ ? renderer_->profileBloomMs() : 0.0)
            << "\nprofile_composite_ms=" << (renderer_ ? renderer_->profileCompositeMs() : 0.0)
            << "\nprofile_hud_ms=" << (renderer_ ? renderer_->profileHudMs : 0.0)
            << "\ngpu_frame_ms=" << (renderer_ ? renderer_->gpuFrameMs : 0.0)
            << "\ngpu_frame_ms_avg=" << (renderer_ ? renderer_->gpuFrameMsAvg : 0.0)
            << "\ngpu_frame_ms_max=" << (renderer_ ? renderer_->gpuFrameMsMax : 0.0)
            << "\ngpu_frame_samples=" << (renderer_ ? renderer_->gpuFrameSamples : 0)
            << "\ngpu_timer=" << (renderer_ && renderer_->gpuTimerAvailable_ ? 1 : 0)
            << "\ngraphics_quality=" << graphicsQualitySettings(options_.quality).name
            << "\nrender_scale=" << graphicsQualitySettings(options_.quality).renderScale
            << "\nrender_width=" << (renderer_ ? renderer_->renderWidth() : width_)
            << "\nrender_height=" << (renderer_ ? renderer_->renderHeight() : height_)
            << "\npost_hdr=" << (renderer_ && renderer_->postActive() ? 1 : 0)
            << "\npost_fallback=" << (renderer_ && renderer_->graphicsFallback_ ? 1 : 0)
            << "\nquality_ssao=" << (renderer_ && renderer_->postActive() && graphicsQualitySettings(options_.quality).ssao ? 1 : 0)
            << "\nquality_bloom=" << (renderer_ && renderer_->postActive() && graphicsQualitySettings(options_.quality).bloom ? 1 : 0)
            << "\nquality_far_shadows=" << (renderer_ && renderer_->farShadowsActive() ? 1 : 0)
            << "\nshadow_map_size=" << graphicsQualitySettings(options_.quality).shadowSize
            << "\nkeyboard_steer=" << keyboardInput_.state().steer
            << "\nkeyboard_throttle=" << keyboardInput_.state().throttle
            << "\nkeyboard_brake=" << keyboardInput_.state().brake
            << "\nkeyboard_shift_requests=" << keyboardShiftRequests_
            << "\nkeyboard_shifts_blocked=" << keyboardShiftsBlocked_
            << "\nkeyboard_last_shift_gate=" << shiftGateResultId(lastShiftGate_)
            << "\nskid_vertices=" << (renderer_ ? renderer_->skidVertexCount() : 0)
            << "\nstatic_vertices=" << (renderer_ ? renderer_->staticVertexCount() : 0)
            << "\nvsync=" << (renderer_ ? (renderer_->vsyncEnabled() ? 1 : 0) : 0)
            << "\nauto_hold=" << (frame_.telemetry.autoHolding ? 1 : 0)
            << "\nstability_active=" << (frame_.telemetry.stabilityActive ? 1 : 0)
            << "\nassist_tc=" << (options_.assists.tractionControl ? 1 : 0)
            << "\nassist_abs=" << (options_.assists.antiLockBrakes ? 1 : 0)
            << "\nassist_esc=" << (options_.assists.stabilityAssist ? 1 : 0)
            << "\nassist_steering=" << (options_.assists.steeringYawRateAssist ? 1 : 0)
            << "\nassist_auto_hold=" << (options_.assists.autoHold ? 1 : 0)
            << "\nassist_idle=" << (options_.assists.idleAssist ? 1 : 0)
            << "\nbarrier_contact=" << (frame_.telemetry.barrierContact ? 1 : 0)
            << "\ncamera=" << camera_.mode
            << "\ngauges_visible=" << (gaugesVisible_ ? 1 : 0)
            << "\ngauge_speed_kmh=" << frame_.telemetry.speedKmh
            << "\ngauge_speed_mph=" << kmhToMph(frame_.telemetry.speedKmh)
            << "\ngauge_speed_full_scale_kmh=" << speedometerFullScaleKmh
            << "\ngauge_rpm=" << frame_.telemetry.rpm
            << "\ngauge_gear=" << frame_.gear
            << "\ngauge_idle_rpm=" << gaugeIdleRpm
            << "\ngauge_rpm_limit=" << gaugeLimitRpm
            << "\ngauge_rpm_full_scale=" << tachometerFullScaleRpm(gaugeLimitRpm)
            << "\ngauge_redline_fraction=" << tachometerLimitFraction(gaugeLimitRpm)
            << "\ngauge_warning_rpm=" << gaugeWarningRpm
            << "\ngauge_warning=" << (gaugeWarning ? 1 : 0)
            << "\ngauge_warning_label=" << limiterWarningLabel(frame_.gear, frame_.telemetry.rpm, gaugeLimitRpm)
            << "\ngauge_limiter_active=" << (gaugeLimiterActive ? 1 : 0)
            << "\ndyno_visible=" << (dynoVisible_ ? 1 : 0)
            << "\ndyno_source=" << (!dynoView_.key.empty()
                ? (dynoFromCache_ ? "cache" : (dynoView_.complete ? "computed" : "partial")) : "none")
            << "\ndyno_curve_engine=" << dynoView_.engineId
            << "\ndyno_complete=" << (dynoView_.complete ? 1 : 0)
            << "\ndyno_computing=" << (dynoView_.computing ? 1 : 0)
            << "\ndyno_progress=" << dynoView_.progress
            << "\ndyno_points=" << dynoView_.points.size()
            << "\ndyno_threads=" << dynoThreadsUsed_
            << "\ndyno_efficiency_cores=" << (dynoEfficiencyCores_ ? 1 : 0)
            << "\ndyno_peak_torque_nm=" << dynoStats.torqueNm
            << "\ndyno_peak_torque_rpm=" << dynoStats.torqueRpm
            << "\ndyno_peak_power_kw=" << dynoStats.powerW / 1000.0
            << "\ndyno_peak_power_hk=" << kilowattsToMetricHorsepower(dynoStats.powerW / 1000.0)
            << "\ndyno_peak_power_rpm=" << dynoStats.powerRpm
            << "\noperating_cycle_valid=" << (frame_.operating.cycleValid ? 1 : 0)
            << "\noperating_cycle_rpm=" << frame_.operating.cycleRpm
            << "\noperating_cycle_torque_nm=" << frame_.operating.cycleTorqueNm
            << "\noperating_cycle_power_kw=" << frame_.operating.cyclePowerW / 1000.0
            << "\noperating_cycle_power_hk=" << kilowattsToMetricHorsepower(frame_.operating.cyclePowerW / 1000.0)
            << "\nengine_instant_rpm=" << frame_.engine.rpm()
            << "\nengine_instant_torque_nm=" << frame_.engine.shaftTorque
            << "\nengine_instant_power_kw=" << frame_.engine.shaftTorque * frame_.engine.omega / 1000.0
            << "\nengine_instant_power_hk=" << kilowattsToMetricHorsepower(frame_.engine.shaftTorque * frame_.engine.omega / 1000.0)
            << "\naudio_latency_ms=" << (player_ ? player_->latencyMs() : -1)
            << "\naudio_underrun_blocks=" << (player_ ? player_->underruns() : 0)
            << "\naudio_device_queue_drains=" << (player_ ? player_->queueDrains() : 0)
            << "\naudio_mastering=" << audioModeName(options_.audio.mastering)
            << "\naudio_source=" << audioModeName(options_.audio.exhaustSource)
            << "\naudio_gate=" << audioModeName(options_.audio.startupGate)
            << "\naudio_propagation=" << audioModeName(options_.audio.propagation)
            << "\naudio_noise=" << audioModeName(options_.audio.flowNoise)
            << "\naudio_exhaust_ir=" << audioModeName(options_.audio.exhaustIr)
            << "\naudio_directivity=" << (options_.audio.exhaustDirectivity ? 1 : 0)
            << "\naudio_agc_weight=" << options_.audio.agcCorrectionWeight
            << "\naudio_modal430_db=" << options_.audio.proceduralMode430GainDb
            << "\naudio_modal430_q=" << options_.audio.proceduralMode430QScale
            << "\naudio_mechanical_layer=" << options_.audio.mechanicalLayerGain
            << "\naudio_intake_layer=" << options_.audio.intakeLayerGain
            << "\naudio_turbulence_layer=" << options_.audio.turbulenceLayerGain
            << "\naudio_valve_seat=" << options_.audio.valveSeatGain
            << "\naudio_shutdown_tail=" << (options_.audio.shutdownTail ? 1 : 0)
            << "\nframes=" << frameCounter_
            << "\nwindow_width=" << width_ << "\nwindow_height=" << height_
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
    std::filesystem::path executablePath_;
    DrivePreset drivePreset_;
    TrackConfig trackConfig_;
    VehicleConfig vehicleConfig_;
    int engineChoice_{};
    std::string engineChoiceId_{"v8"};
    std::string engineChoiceName_{"V8"};
    int trackChoice_{};
    std::string trackChoiceId_{"oval"};
    std::string trackChoiceName_{"OVAL"};
    int gearboxChoice_{};
    LapGhost ghost_;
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
    KeyboardInputFilter keyboardInput_;
    std::uint64_t keyboardShiftRequests_{}, keyboardShiftsBlocked_{};
    ShiftGateResult lastShiftGate_{ShiftGateResult::allowed};
    std::array<double, 240> frameTimes_{};
    int frameTimeIndex_{}, frameTimeCount_{};
    std::uint64_t renderSampleCount_{};
    double renderMsSum_{}, renderMsMax_{};
    std::uint64_t frameCounter_{};
    bool finished_{};
    bool dragging_{};
    bool engineButtonPressed_{};
    bool gearboxButtonPressed_{};
    bool dynoButtonPressed_{};
    bool gaugeButtonPressed_{};
    bool trackButtonPressed_{};
    bool drivelineButtonPressed_{};
    bool assistButtonPressed_{};
    bool dynoVisible_{true};
    bool gaugesVisible_{true};
    std::mutex dynoMutex_;
    DynoSharedState dynoShared_;
    DynoView dynoView_;
    std::unordered_map<std::string, DynoCurve> dynoCache_;
    std::unordered_map<std::string, bool> dynoCacheFromDisk_;
    std::jthread dynoWorker_;
    std::atomic<bool> dynoCancel_{false};
    unsigned dynoThreadsUsed_{};
    bool dynoEfficiencyCores_{};
    bool dynoFromCache_{};
    int lastMouseX_{}, lastMouseY_{};
    std::string error_;
    struct PadState { double throttle{}, brake{}, steer{}; bool handbrake{}, clutch{}; } gamepad_;
    GamepadEdgeTracker gamepadEdges_;
    bool gamepadResync_{}, windowFocused_{true}, xinputLoaded_{};
    HMODULE xinputModule_{};
    XInputGetStateFn xinputGetState_{};
};

} // namespace

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, LPWSTR, int show) {
    Options options;
    int argc{};
    LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (!argv) return 1;
    const auto narrowArg = [](const wchar_t* text) {
        std::string result;
        for (; text && *text; ++text) result.push_back(static_cast<char>(*text));
        return result;
    };
    try {
        for (int i = 1; i < argc; ++i) {
            const std::wstring_view flag = argv[i];
            if (flag == L"--audio-legacy") options.audio = AudioOptions{};
            else if (flag == L"--audio-candidate") options.audio = audioCandidateOptions();
            else if (flag == L"--audio-candidate-full") options.audio = audioCandidateFullOptions();
        }
        auto applyAssistFlag = [&](const std::wstring& option) {
            for (const auto& info : driveAssistPresets) {
                std::wstring id(info.id.begin(), info.id.end());
                if (option == L"--no-" + id) {
                    setDriveAssistEnabled(options.assists, info.assist, false);
                    if (info.assist == DriveAssist::steeringYawRateAssist)
                        options.steeringOverrides.yawRateAssist = false;
                    return true;
                }
                if (option == L"--" + id) {
                    setDriveAssistEnabled(options.assists, info.assist, true);
                    if (info.assist == DriveAssist::steeringYawRateAssist)
                        options.steeringOverrides.yawRateAssist = true;
                    return true;
                }
            }
            return false;
        };
        for (int i = 1; i < argc; ++i) {
            const std::wstring option = argv[i];
            if (applyAssistFlag(option)) continue;
            if (option == L"--autopilot") { options.autopilot = true; continue; }
            if (option == L"--audio-legacy" || option == L"--audio-candidate" || option == L"--audio-candidate-full") { continue; }
            if (option == L"--cuda") { options.cuda = true; continue; }
            if (option == L"--dct") { options.gearbox = GearboxType::dct; options.gearboxExplicit = true; continue; }
            if (option == L"--manual") { options.gearbox = GearboxType::manual; options.gearboxExplicit = true; continue; }
            if (option == L"--sequential") { options.gearbox = GearboxType::sequential; options.gearboxExplicit = true; continue; }
            if (option == L"--automatic") { options.gearbox = GearboxType::automatic; options.gearboxExplicit = true; continue; }
            if (option == L"--hide-dyno" || option == L"--no-dyno") { options.hideDyno = true; continue; }
            if (option == L"--hide-gauges" || option == L"--no-gauges") { options.hideGauges = true; continue; }
            if (option == L"--cutaway") { continue; } // legacy flag: the body shell is no longer drawn
            if (option == L"--raw-steering") { options.steeringOverrides.raw = true; continue; }
            if (option == L"--directivity") { options.audio.exhaustDirectivity = true; continue; }
            if (option == L"--rate-hardening") { options.audio.rateHardening = true; continue; }
            if (option == L"--shutdown-tail") { options.audio.shutdownTail = true; continue; }
            if (i + 1 >= argc) throw std::invalid_argument("missing command-line option value");
            if (option == L"--config") options.config = argv[++i];
            else if (option == L"--engine") {
                const std::wstring name = argv[++i];
                if (name == L"v8") options.engine = "v8";
                else if (name == L"v8-single-intake") options.engine = "v8-single-intake";
                else if (name == L"inline4") options.engine = "inline4";
                else if (name == L"inline6") options.engine = "inline6";
                else if (name == L"boxer6") options.engine = "boxer6";
                else throw std::invalid_argument("expected engine v8, v8-single-intake, inline4, inline6 or boxer6");
            }
            else if (option == L"--gearbox") {
                const std::wstring value = argv[++i];
                if (value == L"dct") options.gearbox = GearboxType::dct;
                else if (value == L"manual") options.gearbox = GearboxType::manual;
                else if (value == L"sequential") options.gearbox = GearboxType::sequential;
                else if (value == L"automatic") options.gearbox = GearboxType::automatic;
                else throw std::invalid_argument("expected gearbox dct, manual, sequential or automatic");
                options.gearboxExplicit = true;
            }
            else if (option == L"--track") {
                const std::wstring value = argv[++i];
                std::string narrow;
                narrow.reserve(value.size());
                for (wchar_t ch : value) narrow.push_back(static_cast<char>(ch));
                if (!parseTrackId(narrow, options.track))
                    throw std::invalid_argument("expected track oval, gp or drag");
                options.trackExplicit = true;
            }
            else if (option == L"--driveline" || option == L"--layout") {
                const std::wstring value = argv[++i];
                std::string narrow;
                narrow.reserve(value.size());
                for (wchar_t ch : value) narrow.push_back(static_cast<char>(ch));
                if (!parseDriveLayout(narrow, options.driveline))
                    throw std::invalid_argument("expected driveline awd, rwd or fwd");
                options.drivelineExplicit = true;
            }
            else if (option == L"--assist") {
                std::string narrow;
                const std::wstring value = argv[++i];
                narrow.reserve(value.size());
                for (wchar_t ch : value) narrow.push_back(static_cast<char>(ch));
                DriveAssist assist{};
                bool enabled = true;
                if (!parseDriveAssistToggle(narrow, assist, enabled))
                    throw std::invalid_argument(
                        "expected --assist NAME=on|off with NAME tc, abs, esc, steering-assist, auto-hold or idle-assist");
                setDriveAssistEnabled(options.assists, assist, enabled);
                if (assist == DriveAssist::steeringYawRateAssist)
                    options.steeringOverrides.yawRateAssist = enabled;
            }
            else if (option == L"--quality" || option == L"--graphics-quality") {
                const std::wstring value = argv[++i];
                std::string narrow;
                narrow.reserve(value.size());
                for (wchar_t ch : value) narrow.push_back(static_cast<char>(ch));
                if (!parseGraphicsQuality(narrow, options.quality))
                    throw std::invalid_argument("expected graphics quality low, medium, high or ultra");
            }
            else if (option == L"--steering") {
                const std::wstring value = argv[++i];
                if (value == L"raw") options.steeringOverrides.raw = true;
                else if (value == L"assisted") options.steeringOverrides.raw = false;
                else throw std::invalid_argument("expected steering assisted or raw");
            }
            else if (option == L"--steering-grip-margin") options.steeringOverrides.gripMargin = std::stod(argv[++i]);
            else if (option == L"--steering-assist-limit") options.steeringOverrides.assistLimit = std::stod(argv[++i]);
            else if (option == L"--steering-yaw-rate-assist") {
                const std::wstring value = argv[++i];
                if (value == L"on") options.steeringOverrides.yawRateAssist = true;
                else if (value == L"off") options.steeringOverrides.yawRateAssist = false;
                else throw std::invalid_argument("expected steering-yaw-rate-assist on or off");
            }
            else if (option == L"--steering-understeer-gradient") options.steeringOverrides.understeerGradient = std::stod(argv[++i]);
            else if (option == L"--steering-smoothing") options.steeringOverrides.smoothing = std::stod(argv[++i]);
            else if (option == L"--steering-yaw-rate-gain") options.steeringOverrides.yawRateGain = std::stod(argv[++i]);
            else if (option == L"--steering-yaw-integral-gain") options.steeringOverrides.yawIntegralGain = std::stod(argv[++i]);
            else if (option == L"--steering-yaw-trim-limit") options.steeringOverrides.yawTrimLimit = std::stod(argv[++i]);
            else if (option == L"--preset") options.preset = argv[++i];
            else if (option == L"--ghost") options.ghost = argv[++i];
            else if (option == L"--log") options.log = argv[++i];
            else if (option == L"--capture") options.capture = argv[++i];
            else if (option == L"--ir") options.ir = argv[++i];
            else if (option == L"--seconds") options.seconds = std::clamp(std::stod(argv[++i]), 0.5, 600.0);
            else if (option == L"--threads") {
                options.threads = static_cast<unsigned>(std::stoi(argv[++i]));
                if (options.threads < 1 || options.threads > 12) throw std::invalid_argument("expected 1 to 12 workers");
            } else if (option == L"--dyno-threads") {
                const int parsed = std::stoi(argv[++i]);
                if (parsed < 1 || parsed > 12) throw std::invalid_argument("expected 1 to 12 dyno curve workers");
                options.dynoThreads = static_cast<unsigned>(parsed);
            } else if (option == L"--camera") {
                const std::wstring cam = argv[++i];
                if (cam == L"chase") options.camera = 0;
                else if (cam == L"front" || cam == L"cockpit") options.camera = 1;
                else if (cam == L"orbit") options.camera = 2;
                else if (cam == L"engine" || cam == L"cutaway") options.camera = 3;
                else throw std::invalid_argument("expected chase, front, orbit or engine camera");
            } else if (option == L"--source") {
                if (!parseExhaustSource(narrowArg(argv[++i]), options.audio.exhaustSource))
                    throw std::invalid_argument("expected runner, tailpipe or outlet-radiation exhaust source");
            } else if (option == L"--mastering") {
                if (!parseMasteringMode(narrowArg(argv[++i]), options.audio.mastering))
                    throw std::invalid_argument("expected mastering legacy, fixed or raw");
            } else if (option == L"--gate") {
                if (!parseStartupGateMode(narrowArg(argv[++i]), options.audio.startupGate))
                    throw std::invalid_argument("expected gate legacy or state");
            } else if (option == L"--propagation") {
                if (!parsePropagationMode(narrowArg(argv[++i]), options.audio.propagation))
                    throw std::invalid_argument("expected propagation legacy or path");
            } else if (option == L"--noise") {
                if (!parseFlowNoiseMode(narrowArg(argv[++i]), options.audio.flowNoise))
                    throw std::invalid_argument("expected noise legacy or state");
            } else if (option == L"--exhaust-ir") {
                if (!parseExhaustIrMode(narrowArg(argv[++i]), options.audio.exhaustIr))
                    throw std::invalid_argument("expected exhaust-ir procedural or dry");
            } else if (option == L"--notches") {
                const std::wstring mode = argv[++i];
                if (mode == L"all") options.audio.notchHalfOrder = options.audio.notchFirstOrder = true;
                else if (mode == L"none") options.audio.notchHalfOrder = options.audio.notchFirstOrder = false;
                else if (mode == L"half") { options.audio.notchHalfOrder = true; options.audio.notchFirstOrder = false; }
                else if (mode == L"first") { options.audio.notchHalfOrder = false; options.audio.notchFirstOrder = true; }
                else throw std::invalid_argument("expected notches all, none, half or first");
            } else if (option == L"--exhaust-gain") options.audio.exhaustStaticGain = std::stod(argv[++i]);
            else if (option == L"--outlet-gain") options.audio.outletRadiationGain = std::stod(argv[++i]);
            else if (option == L"--jet-gain") options.audio.exhaustJetNoiseGain = std::stod(argv[++i]);
            else if (option == L"--intake-gain") options.audio.intakeNoiseGain = std::stod(argv[++i]);
            else if (option == L"--agc-correction") options.audio.agcCorrectionWeight = std::stod(argv[++i]);
            else if (option == L"--agc-base-gain") options.audio.agcBaseGain = std::stod(argv[++i]);
            else if (option == L"--modal-430-gain-db") options.audio.proceduralMode430GainDb = std::stod(argv[++i]);
            else if (option == L"--modal-430-q-scale") options.audio.proceduralMode430QScale = std::stod(argv[++i]);
            else if (option == L"--mechanical-gain") options.audio.mechanicalLayerGain = std::stod(argv[++i]);
            else if (option == L"--mechanical-db")
                options.audio.mechanicalLayerGain = std::pow(10.0, std::stod(argv[++i]) / 20.0);
            else if (option == L"--intake-layer-gain") options.audio.intakeLayerGain = std::stod(argv[++i]);
            else if (option == L"--intake-layer-db")
                options.audio.intakeLayerGain = std::pow(10.0, std::stod(argv[++i]) / 20.0);
            else if (option == L"--turbulence-layer-gain") options.audio.turbulenceLayerGain = std::stod(argv[++i]);
            else if (option == L"--turbulence-layer-db")
                options.audio.turbulenceLayerGain = std::pow(10.0, std::stod(argv[++i]) / 20.0);
            else if (option == L"--valve-seat-gain") options.audio.valveSeatGain = std::stod(argv[++i]);
            else if (option == L"--valve-seat-db")
                options.audio.valveSeatGain = std::pow(10.0, std::stod(argv[++i]) / 20.0);
            else if (option == L"--load-mix") {
                const std::wstring mode = argv[++i];
                if (mode == L"on") options.audio.loadDependentMix = true;
                else if (mode == L"off") options.audio.loadDependentMix = false;
                else throw std::invalid_argument("expected load-mix on or off");
            } else if (option == L"--intake-load-mix") {
                const std::wstring mode = argv[++i];
                if (mode == L"on") options.audio.loadDependentIntakeMix = true;
                else if (mode == L"off") options.audio.loadDependentIntakeMix = false;
                else throw std::invalid_argument("expected intake-load-mix on or off");
            } else if (option == L"--mechanical-load-mix") {
                const std::wstring mode = argv[++i];
                if (mode == L"on") options.audio.loadDependentMechanicalMix = true;
                else if (mode == L"off") options.audio.loadDependentMechanicalMix = false;
                else throw std::invalid_argument("expected mechanical-load-mix on or off");
            }
            else throw std::invalid_argument("unknown command-line option");
        }
        if (!options.config.empty() && !options.engine.empty())
            throw std::invalid_argument("cannot combine --config and --engine");
        validateAudioOptions(options.audio);
        if (!options.ir.empty() && options.audio.exhaustIr == ExhaustIrMode::dry)
            throw std::invalid_argument("cannot combine an external impulse response with dry exhaust filtering");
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
