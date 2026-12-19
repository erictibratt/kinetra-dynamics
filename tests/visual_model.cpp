#include "kinetra/vehicle_visual_model.hpp"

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

                VehicleVisualStaticMeshes meshesA, meshesB;
                VehicleVisualMetrics staticA{}, staticB{};
                buildVehicleVisualStatic(layoutPreset.vehicle, info, meshesA, staticA);
                buildVehicleVisualStatic(layoutPreset.vehicle, info, meshesB, staticB);

                requireIdenticalBuilder(meshesA.opaque, meshesB.opaque, label + " opaque");
                requireIdenticalBuilder(meshesA.transparent, meshesB.transparent, label + " transparent");
                requireIdenticalBuilder(meshesA.wheel, meshesB.wheel, label + " wheel");
                requireIdenticalBuilder(meshesA.tire, meshesB.tire, label + " tire");
                requireIdenticalBuilder(meshesA.caliper, meshesB.caliper, label + " caliper");
                checkBuilderVertices(meshesA.opaque, label + " opaque");
                checkBuilderVertices(meshesA.transparent, label + " transparent");
                checkBuilderVertices(meshesA.wheel, label + " wheel");
                checkBuilderVertices(meshesA.tire, label + " tire");
                checkBuilderVertices(meshesA.caliper, label + " caliper");

                require(staticA.headerClearance == staticB.headerClearance &&
                        staticA.headerBendRadius == staticB.headerBendRadius &&
                        staticA.visualCollectorCount == staticB.visualCollectorCount &&
                        staticA.visualPrimaryCount == staticB.visualPrimaryCount,
                        label + ": header metrics differ between deterministic builds");
                require(std::isfinite(staticA.headerClearance) &&
                        staticA.headerClearance > 0.002,
                        label + ": header clearance must be finite and greater than 2 mm");
                require(std::isfinite(staticA.headerBendRadius) &&
                        staticA.headerBendRadius > 0.0,
                        label + ": header bend radius must be finite and positive");
                require(staticA.visualPrimaryCount == preset.primaries,
                        label + ": primary count mismatch");
                require(staticA.visualCollectorCount == preset.collectors,
                        label + ": collector count mismatch");
                require(!meshesA.opaque.vertices.empty(), label + ": opaque mesh is empty");
                require(!meshesA.wheel.vertices.empty(), label + ": wheel mesh is empty");
                require(!meshesA.tire.vertices.empty(), label + ": tire mesh is empty");
                require(!meshesA.caliper.vertices.empty(), label + ": caliper mesh is empty");

                const VehicleVisualMetrics dynamic = checkDynamicBuild(layoutPreset.vehicle, info, label);

                std::cout << "[PASS] " << std::setw(17) << std::left << label << std::right
                          << " parts=" << parts.size()
                          << " materials=" << materialIds.size()
                          << " static=" << (meshesA.opaque.vertices.size() +
                                            meshesA.transparent.vertices.size())
                          << " wheel=" << meshesA.wheel.vertices.size()
                          << " tire=" << meshesA.tire.vertices.size()
                          << " caliper=" << meshesA.caliper.vertices.size()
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
