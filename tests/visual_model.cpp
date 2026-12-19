#include "kinetra/vehicle_visual_model.hpp"
#include "kinetra/vehicle_visual_library.hpp"

#include "kinetra/config.hpp"
#include "kinetra/driveline.hpp"
#include "kinetra/engine.hpp"
#include "kinetra/mechanics.hpp"
#include "kinetra/presets.hpp"
#include "kinetra/track.hpp"
#include "kinetra/vehicle.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace {

using namespace kinetra;

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

bool finiteArray3(const std::array<float, 3>& values) {
    return std::isfinite(values[0]) && std::isfinite(values[1]) && std::isfinite(values[2]);
}

bool finiteV3(const visual::V3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool finiteM4(const visual::M4& m) {
    return std::all_of(std::begin(m.m), std::end(m.m),
                       [](float value) { return std::isfinite(value); });
}

void checkBuilderVertices(const visual::Builder& builder, const std::string& label) {
    for (const auto& vertex : builder.vertices) {
        bool finite = true;
        for (float value : vertex.p) finite = finite && std::isfinite(value);
        for (float value : vertex.n) finite = finite && std::isfinite(value);
        for (float value : vertex.c) finite = finite && std::isfinite(value);
        for (float value : vertex.uv) finite = finite && std::isfinite(value);
        finite = finite && std::isfinite(vertex.rough) && std::isfinite(vertex.metal);
        require(finite, label + ": nonfinite vertex data");
    }
    for (const auto& vertex : builder.textVertices) {
        bool finite = true;
        for (float value : vertex.p) finite = finite && std::isfinite(value);
        for (float value : vertex.n) finite = finite && std::isfinite(value);
        for (float value : vertex.c) finite = finite && std::isfinite(value);
        for (float value : vertex.uv) finite = finite && std::isfinite(value);
        finite = finite && std::isfinite(vertex.rough) && std::isfinite(vertex.metal);
        require(finite, label + ": nonfinite text vertex data");
    }
}

void requireIdenticalBuilder(const visual::Builder& a, const visual::Builder& b,
                             const std::string& label) {
    require(a.vertices.size() == b.vertices.size(), label + ": vertex count mismatch");
    require(a.textVertices.size() == b.textVertices.size(), label + ": text vertex count mismatch");
    if (!a.vertices.empty()) {
        require(std::memcmp(a.vertices.data(), b.vertices.data(),
                            a.vertices.size() * sizeof(visual::Vtx)) == 0,
                label + ": vertex bytes differ between deterministic builds");
    }
    if (!a.textVertices.empty()) {
        require(std::memcmp(a.textVertices.data(), b.textVertices.data(),
                            a.textVertices.size() * sizeof(visual::Vtx)) == 0,
                label + ": text vertex bytes differ between deterministic builds");
    }
}

std::size_t countPrefix(const std::vector<VisualPartDescriptor>& parts, std::string_view prefix) {
    return static_cast<std::size_t>(std::count_if(parts.begin(), parts.end(),
        [&](const VisualPartDescriptor& part) {
            return part.id.rfind(prefix, 0) == 0;
        }));
}

bool hasPart(const std::vector<VisualPartDescriptor>& parts, std::string_view id) {
    return std::any_of(parts.begin(), parts.end(),
                       [&](const VisualPartDescriptor& part) { return part.id == id; });
}

void checkPartDescriptors(const std::vector<VisualPartDescriptor>& parts,
                          const VisualEngineInfo& info, DriveLayout layout,
                          const std::vector<std::string>& materialIds,
                          const std::string& label) {
    static const std::array<std::string_view, 35> required{{
        "frame_main", "frame_front_cradle", "frame_rear_cradle",
        "engine_block", "engine_crank", "engine_flywheel",
        "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr",
        "tire_fl", "tire_fr", "tire_rl", "tire_rr",
        "rotor_fl", "rotor_fr", "rotor_rl", "rotor_rr",
        "caliper_fl", "caliper_fr", "caliper_rl", "caliper_rr",
        "upright_fl", "upright_fr", "upright_rl", "upright_rr",
        "wishbone_upper_fl", "coilover_fl", "steering_rack", "steering_link_fl",
        "exhaust_header_0", "exhaust_tailpipe_0",
        "transaxle_case", "front_differential", "rear_differential",
    }};

    std::unordered_set<std::string> ids;
    for (const auto& part : parts) {
        require(!part.id.empty(), label + ": empty part id");
        require(ids.insert(part.id).second, label + ": duplicate part id " + part.id);
    }
    std::unordered_set<std::string> materials(materialIds.begin(), materialIds.end());
    for (const auto& part : parts) {
        require(part.parent.empty() || ids.count(part.parent) != 0,
                label + ": unresolved parent '" + part.parent + "' for part " + part.id);
        require(finiteArray3(part.pivot), label + ": nonfinite pivot for " + part.id);
        require(finiteArray3(part.axis), label + ": nonfinite axis for " + part.id);
        require(materials.count(part.material) != 0,
                label + ": unknown material '" + part.material + "' for part " + part.id);
    }
    for (std::string_view id : required) {
        require(ids.count(std::string(id)) != 0,
                label + ": missing required part id " + std::string(id));
    }

    const std::size_t count = static_cast<std::size_t>(info.count);
    require(countPrefix(parts, "engine_piston_") == count,
            label + ": piston descriptor count does not equal cylinder count");
    require(countPrefix(parts, "engine_rod_") == count,
            label + ": rod descriptor count does not equal cylinder count");
    require(countPrefix(parts, "engine_cam_") == 2 * count,
            label + ": cam descriptor count does not equal two per cylinder");
    require(countPrefix(parts, "engine_valve_") == 2 * count,
            label + ": valve descriptor count does not equal two per cylinder");
    require(countPrefix(parts, "intake_runner_") == count,
            label + ": intake runner descriptor count does not equal cylinder count");
    require(countPrefix(parts, "exhaust_header_") == count,
            label + ": exhaust header descriptor count does not equal cylinder count");

    const bool hasPropshaft = hasPart(parts, "propshaft");
    require(layout == DriveLayout::rearWheelDrive ? !hasPropshaft : hasPropshaft,
            label + ": propshaft presence does not match drive layout");
    const std::size_t halfshafts = countPrefix(parts, "halfshaft_");
    const std::size_t expectedHalfshafts = layout == DriveLayout::allWheelDrive ? 4u : 2u;
    require(halfshafts == expectedHalfshafts,
            label + ": halfshaft descriptor count does not match drive layout");
    if (layout == DriveLayout::rearWheelDrive) {
        require(!hasPart(parts, "halfshaft_fl") && !hasPart(parts, "halfshaft_fr") &&
                hasPart(parts, "halfshaft_rl") && hasPart(parts, "halfshaft_rr"),
                label + ": RWD halfshafts must be rear-only");
    } else if (layout == DriveLayout::frontWheelDrive) {
        require(hasPart(parts, "halfshaft_fl") && hasPart(parts, "halfshaft_fr") &&
                !hasPart(parts, "halfshaft_rl") && !hasPart(parts, "halfshaft_rr"),
                label + ": FWD halfshafts must be front-only");
    } else {
        require(hasPart(parts, "halfshaft_fl") && hasPart(parts, "halfshaft_fr") &&
                hasPart(parts, "halfshaft_rl") && hasPart(parts, "halfshaft_rr"),
                label + ": AWD requires all four halfshafts");
    }
}

VehicleVisualMetrics checkDynamicBuild(const VehicleConfig& vehicleConfig,
                                       const VisualEngineInfo& info,
                                       const std::string& label) {
    VehicleState vehicle;
    vehicle.orientation = Quat::identity();
    for (double& height : vehicle.wheelHeight) height = vehicleConfig.tire.radius;
    const EngineState engine{};
    Track::Surface surface;
    surface.height = 0.0;
    surface.normalX = 0.0;
    surface.normalY = 0.0;
    surface.normalZ = 1.0;

    std::array<double, 4> angles{0.1, 0.2, 0.3, 0.4};
    visual::Builder opaqueA, transparentA, opaqueB, transparentB;
    VehicleVisualMetrics metricsA{}, metricsB{};

    buildVehicleVisualDynamic(vehicleConfig, vehicle, engine, surface, info, angles,
                              opaqueA, transparentA, metricsA);
    checkBuilderVertices(opaqueA, label + " dynamic opaque");
    checkBuilderVertices(transparentA, label + " dynamic transparent");
    require(!opaqueA.vertices.empty(), label + ": dynamic opaque mesh is empty");

    require(std::isfinite(metricsA.wheelCenterError) && metricsA.wheelCenterError < 1e-5,
            label + ": wheel center error out of tolerance");
    require(std::isfinite(metricsA.wheelSteerError) && metricsA.wheelSteerError < 0.001,
            label + ": wheel steer error out of tolerance");
    require(std::isfinite(metricsA.wheelCamberError) && metricsA.wheelCamberError < 0.001,
            label + ": wheel camber error out of tolerance");
    for (std::size_t i = 0; i < 4; ++i) {
        require(finiteM4(metricsA.uprightTransforms[i]), label + ": nonfinite upright transform");
        require(finiteM4(metricsA.wheelTransforms[i]), label + ": nonfinite wheel transform");
        require(finiteV3(metricsA.contactNormal[i]), label + ": nonfinite contact normal");
        require(std::isfinite(metricsA.contactOffset[i]), label + ": nonfinite contact offset");
    }

    angles = {0.5, 0.6, 0.7, 0.8};
    buildVehicleVisualDynamic(vehicleConfig, vehicle, engine, surface, info, angles,
                              opaqueB, transparentB, metricsB);
    double maxWheelTransformDelta = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t entry = 0; entry < 16; ++entry) {
            maxWheelTransformDelta = std::max(maxWheelTransformDelta,
                static_cast<double>(std::abs(metricsA.wheelTransforms[i].m[entry] -
                                             metricsB.wheelTransforms[i].m[entry])));
        }
    }
    require(maxWheelTransformDelta > 1e-4,
            label + ": wheel transforms did not change with visualWheelAngle");
    return metricsA;
}

bool sameColor(const visual::Color& a, const visual::Color& b) {
    return a.r == b.r && a.g == b.g && a.b == b.b && a.a == b.a &&
           a.rough == b.rough && a.metal == b.metal &&
           a.clearcoat == b.clearcoat && a.emissive == b.emissive;
}

visual::Builder buildHelperMesh(visual::VehicleVisualLod lodValue) {
    const auto& lod = visual::vehicleVisualLodSettings(lodValue);
    visual::Builder b;
    const visual::Color steel = visual::vehicleVisualMaterialColor("steel");
    const visual::Color cast = visual::vehicleVisualMaterialColor("cast_aluminium");
    visual::addBolt(b, {0.0f, 0.0f, 0.0f}, {0, 0, 1}, 0.010f, 0.010f, steel, lod, steel);
    visual::addBoltCircle(b, {0.0f, 0.0f, 0.05f}, {0, 0, 1}, 0.050f, 8, 0.006f, 0.008f,
                          steel, steel, lod);
    visual::addFlange(b, {0.0f, 0.0f, 0.10f}, {0, 0, 1}, 0.020f, 0.060f, 0.010f, cast,
                      6, 0.006f, steel, steel, lod);
    visual::addPipeClamp(b, {0.0f, 0.0f, 0.20f}, {1, 0, 0}, 0.020f, 0.012f, steel, steel, lod);
    visual::addWeldCollar(b, {0.0f, 0.0f, 0.30f}, {0, 1, 0}, 0.020f, 0.012f, steel, lod);
    visual::addGroovedPulley(b, {0.0f, 0.0f, 0.40f}, {0, 0, 1}, 0.060f, 0.030f, 3, cast, lod);
    visual::addVentedRotor(b, {0.0f, 0.0f, 0.50f}, {0, 1, 0}, 0.060f, 0.150f,
                           0.016f, 0.008f, 20, steel, lod);
    visual::addGusset(b, {0.0f, 0.0f, 0.0f}, {0.10f, 0, 0}, {0, 0.10f, 0}, 0.008f, cast);
    visual::addCastRibs(b, {0.0f, 0.0f, 0.60f}, {0, 0, 1}, {1, 0, 0}, 0.20f, 0.12f,
                        5, 0.010f, 0.008f, cast, lod);
    return b;
}

void checkVisualLibrary(const std::vector<std::string>& materialIds) {
    const auto palette = visual::vehicleVisualMaterialPalette();
    require(palette.size() == materialIds.size(),
            "visual material palette size does not match vehicleVisualMaterialIds()");
    for (std::size_t i = 0; i < palette.size(); ++i) {
        require(palette[i].id == materialIds[i],
                "visual material palette order/id differs at index " + std::to_string(i));
        require(visual::isVehicleVisualMaterial(palette[i].id),
                "palette id not recognised by isVehicleVisualMaterial");
        const visual::Color lookedUp = visual::vehicleVisualMaterialColor(palette[i].id);
        require(sameColor(lookedUp, palette[i].color),
                "palette lookup differs for " + std::string(palette[i].id));
        require(std::isfinite(palette[i].color.r) && std::isfinite(palette[i].color.g) &&
                std::isfinite(palette[i].color.b) && std::isfinite(palette[i].color.a) &&
                std::isfinite(palette[i].color.rough) && std::isfinite(palette[i].color.metal),
                "nonfinite palette colour for " + std::string(palette[i].id));
    }
    require(!visual::isVehicleVisualMaterial("unknown_material"),
            "unknown material id was validated as known");
    const visual::Color fallback = visual::vehicleVisualMaterialFallback();
    require(sameColor(visual::vehicleVisualMaterialColor("unknown_material"), fallback),
            "unknown material did not return the palette fallback");
    const visual::Color custom = visual::material(0.1f, 0.2f, 0.3f, 0.8f, 0.1f);
    require(sameColor(visual::vehicleVisualMaterialColorOr("unknown_material", custom), custom),
            "unknown material did not return the supplied fallback");

    const auto& full = visual::vehicleVisualLodSettings(visual::VehicleVisualLod::full);
    const auto& reduced = visual::vehicleVisualLodSettings(visual::VehicleVisualLod::reduced);
    const auto& minimal = visual::vehicleVisualLodSettings(visual::VehicleVisualLod::minimal);
    require(std::string(visual::vehicleVisualLodName(visual::VehicleVisualLod::full)) == "full" &&
            std::string(visual::vehicleVisualLodName(visual::VehicleVisualLod::reduced)) == "reduced" &&
            std::string(visual::vehicleVisualLodName(visual::VehicleVisualLod::minimal)) == "minimal",
            "unexpected visual LOD names");
    require(full.detailDensity >= reduced.detailDensity &&
            reduced.detailDensity >= minimal.detailDensity,
            "detail density is not non-increasing with lower LOD");
    for (int fullValue : {12, 24, 48, 64}) {
        require(full.scaledSegments(fullValue) >= reduced.scaledSegments(fullValue) &&
                reduced.scaledSegments(fullValue) >= minimal.scaledSegments(fullValue),
                "scaledSegments is not non-increasing with lower LOD");
    }
    for (int fullValue : {4, 5, 8, 20}) {
        require(full.scaledCount(fullValue) >= reduced.scaledCount(fullValue) &&
                reduced.scaledCount(fullValue) >= minimal.scaledCount(fullValue),
                "scaledCount is not non-increasing with lower LOD");
    }

    const visual::Builder helperFullA = buildHelperMesh(visual::VehicleVisualLod::full);
    const visual::Builder helperFullB = buildHelperMesh(visual::VehicleVisualLod::full);
    const visual::Builder helperReduced = buildHelperMesh(visual::VehicleVisualLod::reduced);
    const visual::Builder helperMinimal = buildHelperMesh(visual::VehicleVisualLod::minimal);
    requireIdenticalBuilder(helperFullA, helperFullB, "helper mesh");
    checkBuilderVertices(helperFullA, "helper full");
    checkBuilderVertices(helperReduced, "helper reduced");
    checkBuilderVertices(helperMinimal, "helper minimal");
    require(!helperFullA.vertices.empty() && !helperReduced.vertices.empty() &&
            !helperMinimal.vertices.empty(), "helper mesh is empty");
    require(helperFullA.vertices.size() >= helperReduced.vertices.size() &&
            helperReduced.vertices.size() >= helperMinimal.vertices.size(),
            "helper mesh vertex counts are not non-increasing with LOD");
}

struct PresetExpectation {
    const char* name;
    int primaries;
    int collectors;
};

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 2)
            throw std::runtime_error("expected path to configs directory");
        const std::filesystem::path configsDir = argv[1];
        require(std::filesystem::exists(configsDir / "v8.json"),
                "configs directory does not contain v8.json: " + configsDir.string());

        DrivePreset defaultPreset = defaultDrivePreset();
        defaultPreset.validate();
        DrivePreset loadedPreset = loadDrivePreset(configsDir / "r8-oval.json");
        loadedPreset.validate();

        const std::vector<std::string> materialIds = vehicleVisualMaterialIds();
        require(materialIds.size() == 14,
                "expected 14 visual material ids, got " + std::to_string(materialIds.size()));
        {
            const std::unordered_set<std::string> unique(materialIds.begin(), materialIds.end());
            require(unique.size() == materialIds.size(), "visual material ids are not unique");
        }
        checkVisualLibrary(materialIds);

        const std::array<PresetExpectation, 5> presets{{
            {"v8", 8, 2},
            {"v8-single-intake", 8, 2},
            {"boxer6", 6, 2},
            {"inline4", 4, 1},
            {"inline6", 6, 2},
        }};
        const std::array<DriveLayout, 3> layouts{{
            DriveLayout::allWheelDrive,
            DriveLayout::rearWheelDrive,
            DriveLayout::frontWheelDrive,
        }};

        for (const auto& preset : presets) {
            const EngineConfig engineConfig = loadConfig(configsDir / (std::string(preset.name) + ".json"));
            const std::size_t expectedCylinders = geometry(engineConfig).size();
            for (DriveLayout layout : layouts) {
                DrivePreset layoutPreset = loadedPreset;
                applyDriveLayout(layoutPreset, layout);
                layoutPreset.validate();
                require(layoutPreset.driveline.layout == layout,
                        "applyDriveLayout did not preserve requested layout");

                const std::string label = std::string(preset.name) + "/" +
                    std::string(driveLayoutId(layout));
                const VisualEngineInfo info =
                    makeVisualEngineInfo(engineConfig, layout, layoutPreset.driveline.finalDrive);
                require(info.valid, label + ": visual engine info is invalid");
                require(static_cast<std::size_t>(info.count) == expectedCylinders,
                        label + ": visual cylinder count does not match geometry()");
                require(info.layout == layout, label + ": visual layout mismatch");

                const auto parts = vehicleVisualPartDescriptors(layoutPreset.vehicle, info);
                require(!parts.empty(), label + ": no visual part descriptors");
                checkPartDescriptors(parts, info, layout, materialIds, label);

                const std::array<visual::VehicleVisualLod, 3> lodLevels{{
                    visual::VehicleVisualLod::full,
                    visual::VehicleVisualLod::reduced,
                    visual::VehicleVisualLod::minimal,
                }};
                std::array<std::size_t, 3> staticCounts{}, wheelCounts{}, tireCounts{}, caliperCounts{};
                std::array<std::size_t, 3> transparentCounts{};
                VehicleVisualStaticMeshes meshesA;
                VehicleVisualMetrics staticA{};
                for (std::size_t lodIndex = 0; lodIndex < lodLevels.size(); ++lodIndex) {
                    const auto lodValue = lodLevels[lodIndex];
                    const std::string lodLabel = label + "/" +
                        visual::vehicleVisualLodName(lodValue);
                    VehicleVisualStaticMeshes meshesLodA, meshesLodB;
                    VehicleVisualMetrics metricsLodA{}, metricsLodB{};

                    // The 4-argument API is the default full-LOD overload.
                    if (lodValue == visual::VehicleVisualLod::full)
                        buildVehicleVisualStatic(layoutPreset.vehicle, info, meshesLodA, metricsLodA);
                    else
                        buildVehicleVisualStatic(layoutPreset.vehicle, info, meshesLodA,
                                                 metricsLodA, lodValue);
                    buildVehicleVisualStatic(layoutPreset.vehicle, info, meshesLodB,
                                             metricsLodB, lodValue);

                    requireIdenticalBuilder(meshesLodA.opaque, meshesLodB.opaque, lodLabel + " opaque");
                    requireIdenticalBuilder(meshesLodA.transparent, meshesLodB.transparent,
                                            lodLabel + " transparent");
                    requireIdenticalBuilder(meshesLodA.wheel, meshesLodB.wheel, lodLabel + " wheel");
                    requireIdenticalBuilder(meshesLodA.tire, meshesLodB.tire, lodLabel + " tire");
                    requireIdenticalBuilder(meshesLodA.caliper, meshesLodB.caliper, lodLabel + " caliper");
                    checkBuilderVertices(meshesLodA.opaque, lodLabel + " opaque");
                    checkBuilderVertices(meshesLodA.transparent, lodLabel + " transparent");
                    checkBuilderVertices(meshesLodA.wheel, lodLabel + " wheel");
                    checkBuilderVertices(meshesLodA.tire, lodLabel + " tire");
                    checkBuilderVertices(meshesLodA.caliper, lodLabel + " caliper");

                    require(metricsLodA.headerClearance == metricsLodB.headerClearance &&
                            metricsLodA.headerBendRadius == metricsLodB.headerBendRadius &&
                            metricsLodA.visualCollectorCount == metricsLodB.visualCollectorCount &&
                            metricsLodA.visualPrimaryCount == metricsLodB.visualPrimaryCount,
                            lodLabel + ": header metrics differ between deterministic builds");
                    require(std::isfinite(metricsLodA.headerClearance) &&
                            metricsLodA.headerClearance > 0.002,
                            lodLabel + ": header clearance must be finite and greater than 2 mm");
                    require(std::isfinite(metricsLodA.headerBendRadius) &&
                            metricsLodA.headerBendRadius > 0.0,
                            lodLabel + ": header bend radius must be finite and positive");
                    require(metricsLodA.visualPrimaryCount == preset.primaries,
                            lodLabel + ": primary count mismatch");
                    require(metricsLodA.visualCollectorCount == preset.collectors,
                            lodLabel + ": collector count mismatch");
                    require(!meshesLodA.opaque.vertices.empty(), lodLabel + ": opaque mesh is empty");
                    require(!meshesLodA.wheel.vertices.empty(), lodLabel + ": wheel mesh is empty");
                    require(!meshesLodA.tire.vertices.empty(), lodLabel + ": tire mesh is empty");
                    require(!meshesLodA.caliper.vertices.empty(), lodLabel + ": caliper mesh is empty");
                    if (lodIndex == 0) {
                        require(metricsLodA.headerClearance == metricsLodB.headerClearance,
                                lodLabel + ": header clearance deterministic mismatch");
                        meshesA = meshesLodA;
                        staticA = metricsLodA;
                    } else {
                        require(metricsLodA.headerClearance == staticA.headerClearance &&
                                metricsLodA.headerBendRadius == staticA.headerBendRadius &&
                                metricsLodA.visualPrimaryCount == staticA.visualPrimaryCount &&
                                metricsLodA.visualCollectorCount == staticA.visualCollectorCount,
                                lodLabel + ": header metrics changed with LOD");
                    }
                    staticCounts[lodIndex] = meshesLodA.opaque.vertices.size() +
                                             meshesLodA.transparent.vertices.size();
                    transparentCounts[lodIndex] = meshesLodA.transparent.vertices.size();
                    wheelCounts[lodIndex] = meshesLodA.wheel.vertices.size();
                    tireCounts[lodIndex] = meshesLodA.tire.vertices.size();
                    caliperCounts[lodIndex] = meshesLodA.caliper.vertices.size();
                }
                for (int i = 0; i < 2; ++i) {
                    require(staticCounts[static_cast<std::size_t>(i)] >=
                            staticCounts[static_cast<std::size_t>(i + 1)],
                            label + ": static vertex count increases at lower LOD");
                    require(transparentCounts[static_cast<std::size_t>(i)] >=
                            transparentCounts[static_cast<std::size_t>(i + 1)],
                            label + ": transparent vertex count increases at lower LOD");
                    require(wheelCounts[static_cast<std::size_t>(i)] >=
                            wheelCounts[static_cast<std::size_t>(i + 1)],
                            label + ": wheel vertex count increases at lower LOD");
                    require(tireCounts[static_cast<std::size_t>(i)] >=
                            tireCounts[static_cast<std::size_t>(i + 1)],
                            label + ": tire vertex count increases at lower LOD");
                    require(caliperCounts[static_cast<std::size_t>(i)] >=
                            caliperCounts[static_cast<std::size_t>(i + 1)],
                            label + ": caliper vertex count increases at lower LOD");
                }
                require(staticCounts[0] > staticCounts[1] && staticCounts[1] > staticCounts[2],
                        label + ": static LOD vertex counts do not strictly reduce");
                require(wheelCounts[0] > wheelCounts[1] && wheelCounts[1] > wheelCounts[2],
                        label + ": wheel LOD vertex counts do not strictly reduce");

                const VehicleVisualMetrics dynamic = checkDynamicBuild(layoutPreset.vehicle, info, label);

                std::cout << "[PASS] " << std::setw(17) << std::left << label << std::right
                          << " parts=" << parts.size()
                          << " materials=" << materialIds.size()
                          << " static=" << (meshesA.opaque.vertices.size() +
                                            meshesA.transparent.vertices.size())
                          << " wheel=" << meshesA.wheel.vertices.size()
                          << " tire=" << meshesA.tire.vertices.size()
                          << " caliper=" << meshesA.caliper.vertices.size()
                          << " lod_static=" << staticCounts[0] << "/" << staticCounts[1]
                          << "/" << staticCounts[2]
                          << " primaries=" << staticA.visualPrimaryCount
                          << " collectors=" << staticA.visualCollectorCount
                          << std::setprecision(6) << std::fixed
                          << " clearance_m=" << staticA.headerClearance
                          << " bend_radius_m=" << staticA.headerBendRadius
                          << std::defaultfloat << std::setprecision(6)
                          << " wheel_center_error=" << dynamic.wheelCenterError
                          << " steer_error=" << dynamic.wheelSteerError
                          << " camber_error=" << dynamic.wheelCamberError
                          << '\n';
            }
        }
        std::cout << "Visual model validation passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "kinetra_visual_tests failed: " << error.what() << '\n';
        return 1;
    }
}
