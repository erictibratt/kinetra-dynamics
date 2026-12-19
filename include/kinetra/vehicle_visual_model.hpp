#pragma once

#include "kinetra/driveline.hpp"
#include "kinetra/engine.hpp"
#include "kinetra/mechanics.hpp"
#include "kinetra/track.hpp"
#include "kinetra/vehicle.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

// Renderer-independent vehicle visual model (Phase 0 extraction).
// The geometry types and builders in kinetra::visual are plain CPU-side
// vertex generators with no OpenGL/Windows dependency; drive_desktop.cpp
// uploads the resulting vertex buffers unchanged.
namespace kinetra::visual {

// Defined in vehicle_visual_library.hpp (Phase 1 LOD/detail library).
enum class VehicleVisualLod;

using kinetra::Quat;
using kinetra::Vec3;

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
inline float segmentDistance(V3 a0,V3 a1,V3 b0,V3 b1) {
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

inline Color rgba(float r, float g, float b, float a = 1.0f) { return {r, g, b, a, 0.72f, 0.0f}; }
inline Color material(float r, float g, float b, float rough, float metal, float a = 1.0f,
                      float clearcoat = 0.0f, float emissive = 0.0f) {
    return {r, g, b, a, rough, metal, clearcoat, emissive};
}
inline Color withAlpha(Color color, float alpha) { color.a = alpha; return color; }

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

} // namespace kinetra::visual

namespace kinetra {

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

struct VisualPartDescriptor {
    std::string id;
    std::string parent;
    std::string material;
    std::array<float, 3> pivot{0.0f, 0.0f, 0.0f};
    std::array<float, 3> axis{0.0f, 0.0f, 0.0f};
    bool animated{false};
};

// Phase 7A renderer-independent structural frame query. Every structural
// member starts and ends at a declared node; geometry is derived from the
// vehicle configuration (wheelbase/track/tire radius) and engine/transaxle
// packaging anchors. Members and nodes are chassis-local SI metres.
enum class VehicleFrameMemberRole {
    mainRail,
    sill,
    crashBox,
    crossMember,
    diagonalBrace,
    cabinPillar,
    roofRail,
    floorRail,
    tunnelRail,
    mountBracket,
    bumperBeam,
    coolingSupport,
};

enum class VehicleFrameMemberShape {
    extrudedBox,
    tube,
    crashBox,
};

enum class VehicleFrameJointFlag : unsigned {
    none = 0u,
    gusset = 1u << 0,
    boltedFlange = 1u << 1,
    endCap = 1u << 2,
    towerCrown = 1u << 3,
    pickupClevis = 1u << 4,
    mountBracket = 1u << 5,
};

inline constexpr unsigned frameJoint(VehicleFrameJointFlag flag) {
    return static_cast<unsigned>(flag);
}
inline constexpr unsigned operator|(unsigned a, VehicleFrameJointFlag b) {
    return a | static_cast<unsigned>(b);
}

enum class VehicleFrameClearanceCategory {
    wheel,
    header,
    exhaust,
    intake,
    suspension,
};

enum class VehicleFrameClearanceKind {
    box,
    capsule,
};

struct VehicleFrameNode {
    std::string id;
    visual::V3 position{};
    unsigned jointFlags{0u};
};

struct VehicleFrameMember {
    std::string id;
    std::string partId;
    int nodeA{-1};
    int nodeB{-1};
    visual::V3 start{};
    visual::V3 end{};
    VehicleFrameMemberRole role{VehicleFrameMemberRole::mainRail};
    VehicleFrameMemberShape shape{VehicleFrameMemberShape::extrudedBox};
    float width{};
    float height{};
    float bevel{};
    std::string material;
};

struct VehicleFrameClearanceZone {
    std::string id;
    VehicleFrameClearanceCategory category{VehicleFrameClearanceCategory::wheel};
    VehicleFrameClearanceKind kind{VehicleFrameClearanceKind::box};
    visual::V3 min{};
    visual::V3 max{};
    visual::V3 a{};
    visual::V3 b{};
    float radius{};
};

struct VehicleFrameSpec {
    std::vector<VehicleFrameNode> nodes;
    std::vector<VehicleFrameMember> members;
    std::vector<VehicleFrameClearanceZone> clearanceZones;
    int rootNode{-1};
};

[[nodiscard]] VehicleFrameSpec vehicleFrameSpec(const VehicleConfig& cfg,
                                                const VisualEngineInfo& info);

struct VehicleVisualMetrics {
    double headerClearance{};
    double headerBendRadius{};
    int visualCollectorCount{};
    int visualPrimaryCount{};
    double wheelCenterError{}, wheelSteerError{}, wheelCamberError{};
    std::array<visual::M4, 4> uprightTransforms{};
    std::array<visual::M4, 4> wheelTransforms{};
    std::array<visual::V3, 4> contactNormal{};
    std::array<float, 4> contactOffset{};
    // Phase 7B steering mechanism visual kinematics (renderer-independent).
    // All transforms are chassis-local rigid transforms about the neutral
    // mechanism pivots; the wheel/column/pinion rotate by steeringWheelAngle
    // and the rack translates along +Y by rackTravel. Tie-rod endpoints are
    // the actual chassis-local inner rack and outer upright ball-joint points.
    double steeringWheelAngle{};
    double steeringRatio{};
    double rackTravel{};
    visual::M4 steeringWheelTransform{};
    visual::M4 steeringColumnTransform{};
    visual::M4 steeringIntermediateTransform{};
    visual::M4 steeringPinionTransform{};
    visual::M4 steeringRackTransform{};
    std::array<visual::V3, 2> steeringInnerTieRod{};
    std::array<visual::V3, 2> steeringOuterTieRod{};
    visual::V3 steeringWheelAxis{};
};

struct VehicleVisualStaticMeshes {
    visual::Builder opaque;
    visual::Builder transparent;
    visual::Builder wheel;
    visual::Builder tire;
    visual::Builder caliper;
};

[[nodiscard]] std::vector<std::string> vehicleVisualMaterialIds();
[[nodiscard]] VisualEngineInfo makeVisualEngineInfo(const EngineConfig& engine, DriveLayout layout,
                                                     double finalDrive);
[[nodiscard]] std::vector<VisualPartDescriptor> vehicleVisualPartDescriptors(
    const VehicleConfig& cfg, const VisualEngineInfo& info);

void buildVehicleVisualStatic(const VehicleConfig& cfg, const VisualEngineInfo& info,
                              VehicleVisualStaticMeshes& meshes, VehicleVisualMetrics& metrics);

void buildVehicleVisualStatic(const VehicleConfig& cfg, const VisualEngineInfo& info,
                              VehicleVisualStaticMeshes& meshes, VehicleVisualMetrics& metrics,
                              visual::VehicleVisualLod lod);

void buildVehicleVisualDynamic(const VehicleConfig& cfg, const VehicleState& vehicle,
                               const EngineState& engine, const Track::Surface& surface,
                               const VisualEngineInfo& info,
                               const std::array<double, 4>& visualWheelAngle,
                               visual::Builder& carOpaque, visual::Builder& carTransparent,
                               VehicleVisualMetrics& metrics);

void buildVehicleVisualDynamic(const VehicleConfig& cfg, const VehicleState& vehicle,
                               const EngineState& engine, const Track::Surface& surface,
                               const VisualEngineInfo& info,
                               const std::array<double, 4>& visualWheelAngle,
                               visual::Builder& carOpaque, visual::Builder& carTransparent,
                               VehicleVisualMetrics& metrics, visual::VehicleVisualLod lod);

} // namespace kinetra
