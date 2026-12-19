#include "kinetra/vehicle_visual_library.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace kinetra::visual {
namespace {

Color materialWithAlpha(float r, float g, float b, float rough, float metal, float alpha,
                        float clearcoat = 0.0f, float emissive = 0.0f) {
    return material(r, g, b, rough, metal, alpha, clearcoat, emissive);
}

// Phase 5 palette: satin silica/aluminium frame vs. duller cast aluminium and
// dark gunmetal cast iron, neutral machined steel, heat-tinted satin stainless,
// dielectric heat wrap and rubber, and controlled clearcoat highlights.
const std::array<VehicleVisualMaterialDefinition, 14> kPalette{{
    {"aluminium",         material(0.52f, 0.54f, 0.57f, 0.34f, 0.90f, 1.0f, 0.10f, 0.0f)},
    {"cast_aluminium",    material(0.28f, 0.30f, 0.32f, 0.52f, 0.80f)},
    {"cast_iron",         material(0.085f, 0.092f, 0.102f, 0.62f, 0.72f)},
    {"steel",             material(0.33f, 0.355f, 0.38f, 0.30f, 0.92f, 1.0f, 0.04f, 0.0f)},
    {"stainless_exhaust", material(0.50f, 0.39f, 0.27f, 0.31f, 0.91f, 1.0f, 0.10f, 0.0f)},
    {"titanium",          material(0.40f, 0.41f, 0.43f, 0.34f, 0.90f, 1.0f, 0.10f, 0.0f)},
    {"rubber",            material(0.018f, 0.019f, 0.022f, 0.90f, 0.0f)},
    {"carbon_fibre",      material(0.045f, 0.050f, 0.060f, 0.40f, 0.18f, 1.0f, 0.35f, 0.0f)},
    {"bronze",            material(0.55f, 0.31f, 0.13f, 0.32f, 0.88f, 1.0f, 0.10f, 0.0f)},
    {"chrome",            material(0.78f, 0.81f, 0.84f, 0.10f, 0.98f, 1.0f, 0.22f, 0.0f)},
    {"glass",             materialWithAlpha(0.52f, 0.64f, 0.70f, 0.05f, 0.0f, 0.28f, 0.55f, 0.0f)},
    {"paint_clearcoat",   material(0.24f, 0.27f, 0.32f, 0.20f, 0.55f, 1.0f, 0.85f, 0.0f)},
    {"ceramic_brake",     material(0.62f, 0.028f, 0.020f, 0.27f, 0.28f, 1.0f, 0.80f, 0.0f)},
    {"heat_wrap",         material(0.34f, 0.30f, 0.24f, 0.86f, 0.0f)},
}};

constexpr std::array<VehicleVisualLodSettings, 3> kLodSettings{{
    {VehicleVisualLod::full,    "full",    1.00f, 6, true,  true, true},
    {VehicleVisualLod::reduced, "reduced", 0.60f, 6, false, true, true},
    {VehicleVisualLod::minimal, "minimal", 0.30f, 4, false, false, false},
}};

V3 orthonormalAxisBasisU(V3 axis, V3& v) {
    const V3 w = unit(axis);
    const V3 u = unit(cross(w, std::abs(w.z) > 0.9f ? V3{1, 0, 0} : V3{0, 0, 1}));
    v = cross(w, u);
    return u;
}

} // namespace

std::span<const VehicleVisualMaterialDefinition> vehicleVisualMaterialPalette() {
    return kPalette;
}

bool isVehicleVisualMaterial(std::string_view id) {
    return std::any_of(kPalette.begin(), kPalette.end(),
                       [&](const auto& entry) { return entry.id == id; });
}

Color vehicleVisualMaterialFallback() {
    return material(0.50f, 0.50f, 0.50f, 0.75f, 0.0f);
}

Color vehicleVisualMaterialColor(std::string_view id) {
    for (const auto& entry : kPalette)
        if (entry.id == id) return entry.color;
    return vehicleVisualMaterialFallback();
}

Color vehicleVisualMaterialColorOr(std::string_view id, Color fallback) {
    for (const auto& entry : kPalette)
        if (entry.id == id) return entry.color;
    return fallback;
}

int VehicleVisualLodSettings::scaledSegments(int fullSegments, int minimum) const {
    if (fullSegments <= minimum) return fullSegments;
    const int scaled = static_cast<int>(std::lround(static_cast<float>(fullSegments) * detailDensity));
    return std::clamp(scaled, std::min(minimum, fullSegments), fullSegments);
}

int VehicleVisualLodSettings::scaledCount(int fullCount, int minimum) const {
    if (fullCount <= minimum) return fullCount;
    const int scaled = static_cast<int>(std::lround(static_cast<float>(fullCount) * detailDensity));
    return std::clamp(scaled, std::min(minimum, fullCount), fullCount);
}

const VehicleVisualLodSettings& vehicleVisualLodSettings(VehicleVisualLod lod) {
    const auto index = static_cast<std::size_t>(std::clamp(static_cast<int>(lod), 0, 2));
    return kLodSettings[index];
}

const char* vehicleVisualLodName(VehicleVisualLod lod) {
    return vehicleVisualLodSettings(lod).name;
}

M4 orientedBasis(V3 x, V3 y, V3 z) {
    M4 r = M4::identity();
    r.m[0] = x.x; r.m[1] = x.y; r.m[2] = x.z;
    r.m[4] = y.x; r.m[5] = y.y; r.m[6] = y.z;
    r.m[8] = z.x; r.m[9] = z.y; r.m[10] = z.z;
    return r;
}

void addWasher(Builder& b, V3 center, V3 axis, float outerRadius, float thickness,
               Color color, int sides) {
    if (outerRadius <= 0.0f || thickness <= 0.0f) return;
    addRing(b, center, axis, outerRadius * 0.52f, outerRadius, thickness,
            std::max(4, sides), color);
}

void addBolt(Builder& b, V3 seat, V3 axis, float headRadius, float headHeight,
             Color headColor, const VehicleVisualLodSettings& lod,
             Color washerColor, bool washer) {
    if (!lod.smallFasteners || headRadius <= 0.0f || headHeight <= 0.0f) return;
    const V3 dir = unit(axis);
    if (length(dir) < 0.5f) return;
    if (washer && lod.washers && washerColor.a > 0.0f) {
        const float thickness = std::max(0.0012f, headHeight * 0.22f);
        addRing(b, seat + dir * (thickness * 0.5f), dir, headRadius * 0.70f,
                headRadius * 1.55f, thickness, std::max(6, lod.boltSides + 2), washerColor);
    }
    b.cylinder(seat, seat + dir * headHeight, headRadius, headRadius * 0.94f,
               lod.boltSides, headColor, true);
}

void addBoltCircle(Builder& b, V3 center, V3 axis, float ringRadius, int count,
                   float headRadius, float headHeight, Color headColor,
                   Color washerColor, const VehicleVisualLodSettings& lod,
                   float phase) {
    if (!lod.smallFasteners || count <= 0 || ringRadius <= 0.0f) return;
    V3 v;
    const V3 w = unit(axis);
    const V3 u = orthonormalAxisBasisU(w, v);
    const int actual = lod.scaledCount(count, std::min(count, 3));
    for (int i = 0; i < actual; ++i) {
        const float a = phase + 6.283185307f * static_cast<float>(i) / static_cast<float>(actual);
        const V3 radial = u * std::cos(a) + v * std::sin(a);
        addBolt(b, center + radial * ringRadius, w, headRadius, headHeight,
                headColor, lod, washerColor, true);
    }
}

void addRevolvedProfile(Builder& b, V3 origin, V3 axis,
                        const std::vector<std::pair<float, float>>& profile,
                        int sides, Color color) {
    if (profile.size() < 2 || sides < 3) return;
    V3 v;
    const V3 w = unit(axis);
    if (length(w) < 0.5f) return;
    const V3 u = orthonormalAxisBasisU(w, v);
    const float step = 6.28318530718f / static_cast<float>(sides);
    for (std::size_t j = 0; j + 1 < profile.size(); ++j) {
        const float r0 = profile[j].first, h0 = profile[j].second;
        const float r1 = profile[j + 1].first, h1 = profile[j + 1].second;
        const float dr = r1 - r0, dh = h1 - h0;
        const float len = std::sqrt(dr * dr + dh * dh);
        if (len < 1e-9f) continue;
        const float nr = dh / len, ny = -dr / len;
        for (int s = 0; s < sides; ++s) {
            const float a0 = step * static_cast<float>(s);
            const float a1 = a0 + step;
            const auto radial = [&](float a) { return u * std::cos(a) + v * std::sin(a); };
            const auto point = [&](float r, float h, float a) {
                return origin + w * h + radial(a) * r;
            };
            const auto normal = [&](float a) { return radial(a) * nr + w * ny; };
            const V3 p00 = point(r0, h0, a0), p01 = point(r0, h0, a1);
            const V3 p10 = point(r1, h1, a0), p11 = point(r1, h1, a1);
            const V3 n0 = normal(a0), n1 = normal(a1);
            b.vertex(p00, n0, color); b.vertex(p11, n1, color); b.vertex(p01, n1, color);
            b.vertex(p00, n0, color); b.vertex(p10, n0, color); b.vertex(p11, n1, color);
        }
    }
}

void addRing(Builder& b, V3 center, V3 axis, float innerRadius, float outerRadius,
             float thickness, int sides, Color color) {
    if (thickness <= 0.0f || outerRadius <= innerRadius || sides < 3) return;
    const float half = thickness * 0.5f;
    const std::vector<std::pair<float, float>> profile{
        {std::max(0.0f, innerRadius), -half},
        {outerRadius, -half},
        {outerRadius, half},
        {std::max(0.0f, innerRadius), half},
        {std::max(0.0f, innerRadius), -half},
    };
    addRevolvedProfile(b, center, axis, profile, sides, color);
}

void addTorus(Builder& b, V3 center, V3 axis, float majorRadius, float minorRadius,
              int majorSides, int minorSides, Color color) {
    if (majorRadius <= 0.0f || minorRadius <= 0.0f || majorSides < 3 || minorSides < 3) return;
    const V3 w = unit(axis);
    if (length(w) < 0.5f) return;
    V3 v;
    const V3 u = orthonormalAxisBasisU(w, v);
    const auto point = [&](int i, int j) {
        const float theta = 6.28318530718f * static_cast<float>(i) /
                            static_cast<float>(majorSides);
        const float phi = 6.28318530718f * static_cast<float>(j) /
                          static_cast<float>(minorSides);
        const V3 radial = u * std::cos(theta) + v * std::sin(theta);
        const V3 normal = radial * std::cos(phi) + w * std::sin(phi);
        return std::pair<V3, V3>{
            center + radial * (majorRadius + minorRadius * std::cos(phi)) +
                w * (minorRadius * std::sin(phi)),
            normal};
    };
    for (int i = 0; i < majorSides; ++i) {
        for (int j = 0; j < minorSides; ++j) {
            const auto a = point(i, j);
            const auto c = point((i + 1) % majorSides, j);
            const auto d = point((i + 1) % majorSides, (j + 1) % minorSides);
            const auto e = point(i, (j + 1) % minorSides);
            b.vertex(a.first, a.second, color);
            b.vertex(c.first, c.second, color);
            b.vertex(d.first, d.second, color);
            b.vertex(a.first, a.second, color);
            b.vertex(d.first, d.second, color);
            b.vertex(e.first, e.second, color);
        }
    }
}

void addBoltRow(Builder& b, V3 start, V3 end, V3 axis, int count,
                float headRadius, float headHeight, Color headColor,
                Color washerColor, const VehicleVisualLodSettings& lod,
                float inset) {
    if (!lod.smallFasteners || count <= 0) return;
    const V3 dir = unit(axis);
    if (length(dir) < 0.5f) return;
    const int actual = std::max(1, lod.scaledCount(count, std::min(count, 3)));
    V3 first = start, last = end;
    const V3 span = last - first;
    const float spanLength = length(span);
    if (spanLength > 1e-6f && inset > 0.0f) {
        const V3 along = span * (1.0f / spanLength);
        const float clamped = std::min(inset, spanLength * 0.45f);
        first = first + along * clamped;
        last = last - along * clamped;
    }
    for (int i = 0; i < actual; ++i) {
        const float t = actual == 1 ? 0.5f
            : static_cast<float>(i) / static_cast<float>(actual - 1);
        addBolt(b, first + (last - first) * t, dir, headRadius, headHeight,
                headColor, lod, washerColor, true);
    }
}

void addFlange(Builder& b, V3 center, V3 axis, float innerRadius, float outerRadius,
               float thickness, Color flangeColor, int boltCount, float boltRadius,
               Color boltColor, Color washerColor, const VehicleVisualLodSettings& lod,
               int sides, bool boltsOnBothFaces) {
    const V3 dir = unit(axis);
    if (length(dir) < 0.5f) return;
    addRing(b, center, dir, innerRadius, outerRadius, thickness,
            std::max(8, lod.scaledSegments(sides, 10)), flangeColor);
    const float boltRing = (innerRadius + outerRadius) * 0.5f;
    const float face = thickness * 0.5f;
    addBoltCircle(b, center + dir * face, dir, boltRing, boltCount, boltRadius,
                  std::max(0.004f, boltRadius * 1.15f), boltColor, washerColor, lod);
    if (boltsOnBothFaces) {
        addBoltCircle(b, center - dir * face, -dir, boltRing, boltCount, boltRadius,
                      std::max(0.004f, boltRadius * 1.15f), boltColor, washerColor, lod);
    }
}

void addPipeClamp(Builder& b, V3 center, V3 axis, float tubeRadius, float width,
                  Color bandColor, Color boltColor, const VehicleVisualLodSettings& lod,
                  bool withTab, int sides) {
    if (!lod.smallClamps || tubeRadius <= 0.0f || width <= 0.0f) return;
    const V3 dir = unit(axis);
    if (length(dir) < 0.5f) return;
    const float outer = tubeRadius + 0.0045f;
    addRing(b, center, dir, tubeRadius + 0.0005f, outer, width,
            std::max(6, lod.scaledSegments(sides, 8)), bandColor);
    if (withTab && lod.smallFasteners) {
        V3 v;
        const V3 u = orthonormalAxisBasisU(dir, v);
        const float tabRadius = std::max(0.004f, width * 0.42f);
        const V3 seat = center + u * outer;
        addBolt(b, seat, u, tabRadius, tabRadius * 1.15f, boltColor, lod, {}, false);
    }
}

void addWeldCollar(Builder& b, V3 center, V3 axis, float tubeRadius, float width,
                   Color color, const VehicleVisualLodSettings& lod, int sides) {
    if (tubeRadius <= 0.0f || width <= 0.0f) return;
    const V3 dir = unit(axis);
    if (length(dir) < 0.5f) return;
    const int actualSides = std::max(6, lod.scaledSegments(sides, 8));
    const float outer = tubeRadius + 0.0035f;
    const float half = width * 0.5f;
    const float bevel = std::min(width * 0.22f, 0.004f);
    const std::vector<std::pair<float, float>> profile{
        {tubeRadius, -half},
        {outer, -half + bevel},
        {outer, half - bevel},
        {tubeRadius, half},
    };
    addRevolvedProfile(b, center, dir, profile, actualSides, color);
}

void addThreadedCollar(Builder& b, V3 center, V3 axis, float baseRadius, float width,
                       float ridgeDepth, int ridgeCount, Color color,
                       const VehicleVisualLodSettings& lod, int fullSides) {
    if (baseRadius <= 0.0f || width <= 0.0f || ridgeDepth <= 0.0f || ridgeCount <= 0) return;
    const V3 dir = unit(axis);
    if (length(dir) < 0.5f) return;
    const int sides = std::max(6, lod.scaledSegments(fullSides, 8));
    const int ridges = std::max(1, lod.scaledCount(ridgeCount, 2));
    const float half = width * 0.5f;
    const float cell = width / static_cast<float>(ridges);
    std::vector<std::pair<float, float>> profile;
    profile.push_back({baseRadius, -half});
    for (int i = 0; i < ridges; ++i) {
        const float h0 = -half + cell * static_cast<float>(i);
        profile.push_back({baseRadius, h0 + cell * 0.14f});
        profile.push_back({baseRadius + ridgeDepth, h0 + cell * 0.34f});
        profile.push_back({baseRadius + ridgeDepth, h0 + cell * 0.66f});
        profile.push_back({baseRadius, h0 + cell * 0.86f});
    }
    profile.push_back({baseRadius, half});
    addRevolvedProfile(b, center, dir, profile, sides, color);
}

void addGroovedPulley(Builder& b, V3 center, V3 axis, float radius, float width,
                      int grooves, Color color, const VehicleVisualLodSettings& lod,
                      int fullSides) {
    const V3 dir = unit(axis);
    if (length(dir) < 0.5f || radius <= 0.0f || width <= 0.0f) return;
    const int sides = std::max(8, lod.scaledSegments(fullSides, 8));
    const int actualGrooves = std::max(1, lod.scaledCount(grooves, 1));
    const float half = width * 0.5f;
    const float hub = radius * 0.36f;
    const float lip = width * 0.12f;
    const float grooveDepth = std::min(radius * 0.055f, width * 0.18f);
    std::vector<std::pair<float, float>> profile;
    profile.push_back({hub, -half});
    profile.push_back({radius, -half});
    profile.push_back({radius, -half + lip});
    const float span = 2.0f * (half - lip);
    const float cell = span / static_cast<float>(actualGrooves);
    for (int g = 0; g < actualGrooves; ++g) {
        const float h0 = -half + lip + cell * static_cast<float>(g);
        profile.push_back({radius, h0 + cell * 0.22f});
        profile.push_back({radius - grooveDepth, h0 + cell * 0.50f});
        profile.push_back({radius, h0 + cell * 0.78f});
    }
    profile.push_back({radius, half - lip});
    profile.push_back({radius, half});
    profile.push_back({hub, half});
    profile.push_back({hub, -half});
    addRevolvedProfile(b, center, dir, profile, sides, color);
    b.cylinder(center - dir * (half * 0.86f), center + dir * (half * 0.86f),
               hub * 1.02f, hub * 1.02f, sides, color, true);
}

void addVentedRotor(Builder& b, V3 center, V3 axis, float innerRadius, float outerRadius,
                    float outerHalfThickness, float gapHalfThickness, int vaneCount,
                    Color discColor, const VehicleVisualLodSettings& lod, int fullSides) {
    const V3 dir = unit(axis);
    if (length(dir) < 0.5f || innerRadius <= 0.0f || outerRadius <= innerRadius) return;
    const int sides = std::max(12, lod.scaledSegments(fullSides, 16));
    const float plateThickness = outerHalfThickness - gapHalfThickness;
    if (plateThickness <= 0.0f) return;
    const float plateCenter = (outerHalfThickness + gapHalfThickness) * 0.5f;
    for (float sign : {-1.0f, 1.0f}) {
        addRing(b, center + dir * (sign * plateCenter), dir, innerRadius, outerRadius,
                plateThickness, sides, discColor);
    }
    V3 v;
    const V3 w = dir;
    const V3 u = orthonormalAxisBasisU(w, v);
    const int actualVanes = std::max(4, lod.scaledCount(vaneCount, 6));
    const float vaneLength = (outerRadius - innerRadius) * 0.94f;
    const float vaneThickness = std::max(0.006f, (outerRadius - innerRadius) * 0.12f);
    for (int i = 0; i < actualVanes; ++i) {
        const float a = 6.283185307f * static_cast<float>(i) / static_cast<float>(actualVanes);
        const float c = std::cos(a), s = std::sin(a);
        const V3 radial = u * c + v * s;
        const V3 tangent = -u * s + v * c;
        const V3 mid = center + radial * ((innerRadius + outerRadius) * 0.5f);
        const M4 rot = orientedBasis(radial, tangent, w);
        b.box(mid, {vaneLength * 0.5f, vaneThickness * 0.5f, gapHalfThickness * 0.96f},
              discColor, rot);
    }
}

void addGusset(Builder& b, V3 corner, V3 legA, V3 legB, float thickness, Color color) {
    const V3 n = unit(cross(legA, legB));
    if (length(n) < 0.5f || thickness <= 0.0f) return;
    const float half = thickness * 0.5f;
    const V3 p0 = corner, p1 = corner + legA, p2 = corner + legB;
    const V3 o = n * half;
    const V3 p0f = p0 + o, p1f = p1 + o, p2f = p2 + o;
    const V3 p0b = p0 - o, p1b = p1 - o, p2b = p2 - o;
    b.tri(p0f, p1f, p2f, color);
    b.tri(p0b, p2b, p1b, color);
    b.quad(p0b, p1b, p1f, p0f, color);
    b.quad(p1b, p2b, p2f, p1f, color);
    b.quad(p2b, p0b, p0f, p2f, color);
}

void addCastRibs(Builder& b, V3 center, V3 normal, V3 along, float alongLength,
                 float acrossSpan, int count, float ribWidth, float ribHeight,
                 Color color, const VehicleVisualLodSettings& lod) {
    if (count <= 0 || alongLength <= 0.0f || acrossSpan <= 0.0f || ribWidth <= 0.0f ||
        ribHeight <= 0.0f) return;
    const V3 n = unit(normal);
    if (length(n) < 0.5f) return;
    V3 a = along - n * dot(along, n);
    a = unit(a);
    if (length(a) < 0.5f) return;
    const V3 side = unit(cross(n, a));
    const int actual = std::max(1, lod.scaledCount(count, 1));
    const float embed = ribHeight * 0.15f;
    for (int i = 0; i < actual; ++i) {
        const float t = actual == 1 ? 0.0f
            : -acrossSpan * 0.5f + acrossSpan * static_cast<float>(i) /
              static_cast<float>(actual - 1);
        const V3 pos = center + side * t + n * (ribHeight * 0.5f - embed);
        const M4 rot = orientedBasis(a, side, n);
        b.box(pos, {alongLength * 0.5f, ribWidth * 0.5f, ribHeight * 0.5f}, color, rot);
    }
}

} // namespace kinetra::visual
