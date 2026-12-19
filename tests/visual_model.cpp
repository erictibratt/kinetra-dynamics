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
    static const std::vector<std::string_view> required{
        "frame_main", "frame_front_cradle", "frame_rear_cradle",
        "bulkhead", "floor_pan",
        "frame_sill_left", "frame_sill_right",
        "frame_sill_flange_left", "frame_sill_flange_right", "frame_sill_bolt_rows",
        "frame_floor_tunnel", "floor_underbody_left", "floor_underbody_right",
        "floor_crossmember_front", "floor_crossmember_rear",
        "bulkhead_firewall_plate", "bulkhead_firewall_ports", "bulkhead_firewall_bolts",
        "frame_strut_brace_front", "frame_strut_brace_rear",
        "frame_cross_brace_front", "frame_cross_brace_rear",
        "frame_tow_point_front", "frame_tow_point_rear", "brake_line_junction",
        "anti_roll_bar_front", "anti_roll_bar_rear",
        "anti_roll_bushing_front", "anti_roll_bushing_rear",
        "anti_roll_bar_mount_front", "anti_roll_bar_mount_rear",
        "engine_block", "engine_crank", "engine_flywheel",
        "engine_crankcase", "engine_oil_pan", "engine_oil_drain_plug",
        "engine_dipstick", "engine_main_cap_0", "engine_head_0",
        "engine_valve_cover_0", "engine_fuel_rail_0", "engine_fuel_injector_0",
        "engine_intake_plenum_0", "engine_throttle_body_0",
        "engine_throttle_plate_0", "engine_airbox_0",
        "engine_alternator", "engine_pulley_alternator", "engine_starter",
        "engine_water_pump", "engine_pulley_water_pump", "engine_pulley_crank",
        "engine_drive_belt", "engine_accessory_bracket", "engine_flywheel_ring",
        "engine_mount_left", "engine_mount_right",
        "transaxle_mount_left", "transaxle_mount_right",
        "bellhousing_bolt_circle", "bellhousing_ribs", "bellhousing_clutch_slave",
        "exhaust_flange_0", "exhaust_clamp_0",
        "exhaust_muffler_clamp_0", "exhaust_tail_clamp_0",
        "exhaust_primary_collar_0", "exhaust_primary_wrap_0",
        "exhaust_collector_flange_0", "exhaust_collector_hanger_0",
        "exhaust_collector_wrap_0", "exhaust_o2_bung_0", "exhaust_o2_cable_0",
        "exhaust_resonator_0", "exhaust_resonator_clamp_0",
        "exhaust_muffler_hanger_0", "exhaust_tip_rolled_0",
        "exhaust_tail_valve_0_0", "exhaust_tail_valve_0_1",
        "transaxle_case_seam_bolts", "transaxle_case_end_cover",
        "transaxle_cover_bolts", "transaxle_fill_plug", "transaxle_drain_plug",
        "transaxle_oil_filter", "transaxle_oil_cooler_line",
        "transaxle_lower_brace",
        "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr",
        "tire_fl", "tire_fr", "tire_rl", "tire_rr",
        "rotor_fl", "rotor_fr", "rotor_rl", "rotor_rr",
        "caliper_fl", "caliper_fr", "caliper_rl", "caliper_rr",
        "upright_fl", "upright_fr", "upright_rl", "upright_rr",
        "wishbone_upper_fl", "coilover_fl", "steering_rack", "steering_link_fl",
        "steering_rack_housing", "steering_rack_boot_fl", "steering_rack_boot_fr",
        "steering_universal_joint_rack", "steering_column_shaft",
        "steering_universal_joint_cabin", "steering_column_tube", "steering_wheel",
        "exhaust_header_0", "exhaust_tailpipe_0",
        "transaxle_case", "front_differential", "rear_differential",
    };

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
    const std::array<std::string_view, 4> corners{{"fl", "fr", "rl", "rr"}};
    for (std::string_view c : corners) {
        const std::string corner(c);
        static const std::vector<std::string_view> cornerPrefixes{
            "frame_cradle_bracket_", "frame_damper_tower_", "frame_jack_point_",
            "wishbone_pivot_upper_", "wishbone_pivot_lower_",
            "wishbone_ball_joint_upper_", "wishbone_ball_joint_lower_",
            "upright_hub_carrier_", "hub_bearing_cap_", "abs_sensor_",
            "abs_sensor_cable_", "coilover_body_", "coilover_collar_",
            "coilover_spring_seat_", "coilover_bump_stop_", "coilover_top_mount_",
            "steering_tie_rod_end_", "steering_tie_rod_adjuster_",
            "anti_roll_drop_link_", "brake_line_", "brake_hose_",
            "caliper_pads_", "caliper_bolts_", "caliper_bleed_",
            "caliper_retainer_pins_",
            "rotor_hat_", "rotor_retaining_screws_",
            "rotor_vented_disc_", "rotor_drilled_",
            "wheel_hub_", "wheel_lug_nuts_", "wheel_center_cap_",
            "wheel_rim_lip_", "wheel_spoke_", "wheel_spoke_bolts_",
            "wheel_studs_", "wheel_valve_",
            "steering_link_",
        };
        for (std::string_view prefix : cornerPrefixes) {
            const std::string id = std::string(prefix) + corner;
            require(ids.count(id) != 0, label + ": missing required part id " + id);
        }
    }
    const auto requireParent = [&](std::string_view id, std::string_view parent) {
        const auto it = std::find_if(parts.begin(), parts.end(),
            [&](const VisualPartDescriptor& part) { return part.id == id; });
        require(it != parts.end(), label + ": missing part " + std::string(id));
        require(it->parent == parent, label + ": unexpected parent for " + std::string(id));
    };
    requireParent("frame_damper_tower_fl", "frame_front_cradle");
    requireParent("frame_damper_tower_rr", "frame_rear_cradle");
    requireParent("anti_roll_bushing_front", "anti_roll_bar_front");
    requireParent("anti_roll_drop_link_fl", "anti_roll_bar_front");
    requireParent("caliper_pads_fl", "caliper_fl");
    requireParent("brake_hose_fl", "caliper_fl");
    requireParent("wheel_lug_nuts_fl", "wheel_fl");
    requireParent("wheel_rim_lip_fl", "wheel_fl");
    requireParent("wheel_spoke_fl", "wheel_fl");
    requireParent("wheel_valve_fl", "wheel_fl");
    requireParent("rotor_vented_disc_fl", "rotor_fl");
    requireParent("rotor_drilled_fl", "rotor_fl");
    requireParent("caliper_retainer_pins_fl", "caliper_fl");
    requireParent("bellhousing_ribs", "transaxle_case");
    requireParent("bellhousing_clutch_slave", "transaxle_case");
    requireParent("transaxle_case_seam_bolts", "transaxle_case");
    requireParent("transaxle_case_end_cover", "transaxle_case");
    requireParent("transaxle_cover_bolts", "transaxle_case_end_cover");
    requireParent("transaxle_fill_plug", "transaxle_case_end_cover");
    requireParent("transaxle_drain_plug", "transaxle_case");
    requireParent("transaxle_oil_filter", "transaxle_case");
    requireParent("transaxle_oil_cooler_line", "transaxle_oil_filter");
    requireParent("transaxle_lower_brace", "transaxle_case");
    requireParent("exhaust_primary_collar_0", "exhaust_header_0");
    requireParent("exhaust_primary_wrap_0", "exhaust_header_0");
    requireParent("exhaust_collector_flange_0", "exhaust_collector_0");
    requireParent("exhaust_collector_hanger_0", "exhaust_collector_0");
    requireParent("exhaust_collector_wrap_0", "exhaust_collector_0");
    requireParent("exhaust_o2_bung_0", "exhaust_collector_0");
    requireParent("exhaust_o2_cable_0", "exhaust_o2_bung_0");
    requireParent("exhaust_resonator_0", "exhaust_collector_0");
    requireParent("exhaust_resonator_clamp_0", "exhaust_resonator_0");
    requireParent("exhaust_muffler_hanger_0", "exhaust_muffler_0");
    requireParent("exhaust_tip_rolled_0", "exhaust_tailpipe_0");
    requireParent("exhaust_tail_valve_0_0", "exhaust_tailpipe_0");
    requireParent("exhaust_tail_valve_0_1", "exhaust_tailpipe_0");
    requireParent("steering_wheel", "steering_column_shaft");
    requireParent("steering_rack_boot_fr", "steering_rack");

    const std::size_t count = static_cast<std::size_t>(info.count);
    require(countPrefix(parts, "engine_piston_") == count,
            label + ": piston descriptor count does not equal cylinder count");
    require(countPrefix(parts, "engine_rod_") == count,
            label + ": rod descriptor count does not equal cylinder count");
    require(countPrefix(parts, "engine_cam_") == 2 * count,
            label + ": cam descriptor count does not equal two per cylinder");
    require(countPrefix(parts, "engine_valve_") == 3 * count &&
            countPrefix(parts, "engine_valve_cover_") == count,
            label + ": valve/valve-cover descriptor counts do not scale with cylinders");
    require(countPrefix(parts, "engine_head_") == count,
            label + ": head descriptor count does not equal cylinder count");
    require(countPrefix(parts, "engine_valve_cover_") == count,
            label + ": valve cover descriptor count does not equal cylinder count");
    require(countPrefix(parts, "engine_main_cap_") == count + 1,
            label + ": main cap descriptor count does not equal cylinders plus one");
    require(countPrefix(parts, "engine_fuel_injector_") == count,
            label + ": injector descriptor count does not equal cylinder count");
    require(countPrefix(parts, "exhaust_flange_") == count,
            label + ": exhaust flange descriptor count does not equal cylinder count");
    require(countPrefix(parts, "exhaust_primary_collar_") == count &&
            countPrefix(parts, "exhaust_primary_wrap_") == count,
            label + ": exhaust primary collar/wrap descriptor counts do not scale with cylinders");
    require(countPrefix(parts, "intake_runner_") == count,
            label + ": intake runner descriptor count does not equal cylinder count");
    require(countPrefix(parts, "exhaust_header_") == count,
            label + ": exhaust header descriptor count does not equal cylinder count");

    std::array<bool, 2> activeBanks{false, false};
    for (int i = 0; i < info.count && i < 16; ++i)
        activeBanks[static_cast<std::size_t>(std::clamp(info.cylinderBank[i], 0, 1))] = true;
    const std::size_t activeBankCount =
        (activeBanks[0] ? 1u : 0u) + (activeBanks[1] ? 1u : 0u);
    require(countPrefix(parts, "engine_fuel_rail_") == activeBankCount,
            label + ": fuel rail descriptor count does not match active banks");
    require(countPrefix(parts, "engine_intake_plenum_") ==
                static_cast<std::size_t>(info.intakePlenums),
            label + ": intake plenum descriptor count does not match configuration");
    require(countPrefix(parts, "engine_throttle_body_") ==
                static_cast<std::size_t>(info.intakeBranches),
            label + ": throttle body descriptor count does not match intake branches");
    require(countPrefix(parts, "engine_throttle_plate_") ==
                static_cast<std::size_t>(info.intakeBranches),
            label + ": throttle plate descriptor count does not match intake branches");
    require(countPrefix(parts, "engine_airbox_") ==
                static_cast<std::size_t>(info.intakeBranches),
            label + ": airbox descriptor count does not match intake branches");
    require(countPrefix(parts, "exhaust_clamp_") == activeBankCount,
            label + ": exhaust clamp descriptor count does not match active banks");
    require(countPrefix(parts, "exhaust_muffler_clamp_") == activeBankCount,
            label + ": muffler clamp descriptor count does not match active banks");
    require(countPrefix(parts, "exhaust_tail_clamp_") == activeBankCount,
            label + ": tail clamp descriptor count does not match active banks");
    require(countPrefix(parts, "exhaust_collector_flange_") == activeBankCount &&
            countPrefix(parts, "exhaust_collector_hanger_") == activeBankCount &&
            countPrefix(parts, "exhaust_collector_wrap_") == activeBankCount,
            label + ": exhaust collector flange/hanger/wrap descriptors do not match active banks");
    require(countPrefix(parts, "exhaust_o2_bung_") == activeBankCount &&
            countPrefix(parts, "exhaust_o2_cable_") == activeBankCount,
            label + ": O2 bung/cable descriptor count does not match active banks");
    require(countPrefix(parts, "exhaust_resonator_clamp_") == activeBankCount,
            label + ": resonator clamp descriptor count does not match active banks");
    require(countPrefix(parts, "exhaust_muffler_hanger_") == activeBankCount,
            label + ": muffler hanger descriptor count does not match active banks");
    require(countPrefix(parts, "exhaust_tip_rolled_") == activeBankCount &&
            countPrefix(parts, "exhaust_tail_valve_") == 2 * activeBankCount,
            label + ": rolled tip/tail valve descriptor count does not match active banks");

    const auto requireAnimatedRotation = [&](std::string_view id) {
        const auto it = std::find_if(parts.begin(), parts.end(),
            [&](const VisualPartDescriptor& part) { return part.id == id; });
        require(it != parts.end(), label + ": missing animated part " + std::string(id));
        require(it->animated, label + ": part must be animated: " + std::string(id));
        const float axisSq = it->axis[0] * it->axis[0] + it->axis[1] * it->axis[1] +
                             it->axis[2] * it->axis[2];
        require(std::isfinite(axisSq) && axisSq > 0.25f,
                label + ": animated part has invalid axis: " + std::string(id));
    };
    requireAnimatedRotation("engine_pulley_crank");
    requireAnimatedRotation("engine_pulley_alternator");
    requireAnimatedRotation("engine_pulley_water_pump");
    requireAnimatedRotation("engine_throttle_plate_0");
    requireAnimatedRotation("engine_flywheel_ring");
    requireAnimatedRotation("exhaust_tail_valve_0_0");
    requireAnimatedRotation("exhaust_tail_valve_0_1");
    for (std::string_view c : corners) {
        const std::string corner(c);
        requireAnimatedRotation("wishbone_pivot_upper_" + corner);
        requireAnimatedRotation("wishbone_pivot_lower_" + corner);
        requireAnimatedRotation("rotor_hat_" + corner);
        requireAnimatedRotation("rotor_retaining_screws_" + corner);
        requireAnimatedRotation("rotor_vented_disc_" + corner);
        requireAnimatedRotation("rotor_drilled_" + corner);
        requireAnimatedRotation("wheel_hub_" + corner);
        requireAnimatedRotation("wheel_lug_nuts_" + corner);
        requireAnimatedRotation("wheel_center_cap_" + corner);
        requireAnimatedRotation("wheel_rim_lip_" + corner);
        requireAnimatedRotation("wheel_spoke_" + corner);
        requireAnimatedRotation("wheel_spoke_bolts_" + corner);
        requireAnimatedRotation("wheel_studs_" + corner);
        requireAnimatedRotation("wheel_valve_" + corner);
        requireAnimatedRotation("anti_roll_drop_link_" + corner);
    }
    // Caliper retainer pins and other non-rotating caliper hardware stay static.
    for (std::string_view id : {"caliper_retainer_pins_fl", "caliper_retainer_pins_rr"}) {
        const auto it = std::find_if(parts.begin(), parts.end(),
            [&](const VisualPartDescriptor& part) { return part.id == id; });
        require(it != parts.end() && !it->animated,
                label + ": caliper retainer pins must be static: " + std::string(id));
    }
    for (std::string_view id : {"frame_main", "frame_front_cradle", "frame_rear_cradle"}) {
        const auto it = std::find_if(parts.begin(), parts.end(),
            [&](const VisualPartDescriptor& part) { return part.id == id; });
        require(it != parts.end(), label + ": missing chassis root " + std::string(id));
        require(!it->animated, label + ": chassis root must be static: " + std::string(id));
    }

    const bool hasPropshaft = hasPart(parts, "propshaft");
    require(layout == DriveLayout::rearWheelDrive ? !hasPropshaft : hasPropshaft,
            label + ": propshaft presence does not match drive layout");
    const std::size_t propshaftParts = countPrefix(parts, "propshaft_");
    require(propshaftParts == (layout == DriveLayout::rearWheelDrive ? 0u : 6u),
            label + ": propshaft hardware descriptor count does not match drive layout");
    for (std::string_view id : {"propshaft_flange_rear", "propshaft_flange_front",
                                "propshaft_ujoint_rear", "propshaft_ujoint_front",
                                "propshaft_center_bearing", "propshaft_slip_joint"}) {
        require(hasPart(parts, id) == (layout != DriveLayout::rearWheelDrive),
                label + ": propshaft hardware presence mismatch for " + std::string(id));
    }
    if (layout != DriveLayout::rearWheelDrive) {
        requireParent("propshaft_flange_rear", "propshaft");
        requireParent("propshaft_flange_front", "propshaft");
        requireParent("propshaft_ujoint_rear", "propshaft");
        requireParent("propshaft_ujoint_front", "propshaft");
        requireParent("propshaft_center_bearing", "propshaft");
        requireParent("propshaft_slip_joint", "propshaft");
        requireAnimatedRotation("propshaft_flange_rear");
        requireAnimatedRotation("propshaft_center_bearing");
    }
    // Differential covers follow driven axles.
    require(hasPart(parts, "front_differential_cover") ==
                (layout != DriveLayout::rearWheelDrive),
            label + ": front differential cover mismatch for layout");
    require(hasPart(parts, "rear_differential_cover") ==
                (layout != DriveLayout::frontWheelDrive),
            label + ": rear differential cover mismatch for layout");
    require(hasPart(parts, "front_differential_cover_bolts") ==
                (layout != DriveLayout::rearWheelDrive) &&
            hasPart(parts, "front_differential_fill_plug") ==
                (layout != DriveLayout::rearWheelDrive),
            label + ": front differential cover fastener mismatch for layout");
    require(hasPart(parts, "rear_differential_cover_bolts") ==
                (layout != DriveLayout::frontWheelDrive) &&
            hasPart(parts, "rear_differential_drain_plug") ==
                (layout != DriveLayout::frontWheelDrive),
            label + ": rear differential cover fastener mismatch for layout");
    if (layout != DriveLayout::rearWheelDrive)
        requireParent("front_differential_cover_bolts", "front_differential_cover");
    if (layout != DriveLayout::frontWheelDrive) {
        requireParent("rear_differential_cover", "rear_differential");
        requireParent("rear_differential_cover_bolts", "rear_differential_cover");
        requireParent("rear_differential_drain_plug", "rear_differential_cover");
    }
    const std::size_t halfshafts = countPrefix(parts, "halfshaft_");
    const std::size_t expectedHalfshafts = layout == DriveLayout::allWheelDrive ? 4u : 2u;
    require(halfshafts == expectedHalfshafts,
            label + ": halfshaft descriptor count does not match drive layout");
    require(countPrefix(parts, "cv_") == 8 * expectedHalfshafts,
            label + ": CV joint/boot/nut descriptor count does not match driven halfshafts");
    const auto requireDrivenCorner = [&](std::string_view corner, bool driven) {
        const std::string c(corner);
        require(hasPart(parts, "halfshaft_" + c) == driven,
                label + ": halfshaft presence mismatch for " + c);
        for (std::string_view prefix : {"cv_joint_inner_", "cv_joint_outer_",
                                        "cv_boot_inner_", "cv_boot_outer_",
                                        "cv_boot_clamp_inner_", "cv_boot_clamp_outer_",
                                        "cv_spline_", "cv_axle_nut_"}) {
            const std::string id = std::string(prefix) + c;
            require(hasPart(parts, id) == driven,
                    label + ": CV hardware presence mismatch for " + id);
            if (driven) {
                requireParent(id, "halfshaft_" + c);
                requireAnimatedRotation(id);
            }
        }
    };
    requireDrivenCorner("fl", layout != DriveLayout::rearWheelDrive);
    requireDrivenCorner("fr", layout != DriveLayout::rearWheelDrive);
    requireDrivenCorner("rl", layout != DriveLayout::frontWheelDrive);
    requireDrivenCorner("rr", layout != DriveLayout::frontWheelDrive);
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
                                       const std::string& label,
                                       std::array<std::size_t, 3>* dynamicCounts = nullptr) {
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
    visual::Builder opaqueA2, transparentA2;
    VehicleVisualMetrics metricsA{}, metricsB{}, metricsA2{};

    buildVehicleVisualDynamic(vehicleConfig, vehicle, engine, surface, info, angles,
                              opaqueA, transparentA, metricsA);
    buildVehicleVisualDynamic(vehicleConfig, vehicle, engine, surface, info, angles,
                              opaqueA2, transparentA2, metricsA2);
    checkBuilderVertices(opaqueA, label + " dynamic opaque");
    checkBuilderVertices(transparentA, label + " dynamic transparent");
    require(!opaqueA.vertices.empty(), label + ": dynamic opaque mesh is empty");
    requireIdenticalBuilder(opaqueA, opaqueA2, label + " dynamic opaque deterministic");
    requireIdenticalBuilder(transparentA, transparentA2,
                            label + " dynamic transparent deterministic");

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

    if (dynamicCounts) {
        (*dynamicCounts)[0] = opaqueA.vertices.size() + transparentA.vertices.size();
        std::size_t previous = (*dynamicCounts)[0];
        const std::array<visual::VehicleVisualLod, 2> lowerLods{{
            visual::VehicleVisualLod::reduced,
            visual::VehicleVisualLod::minimal,
        }};
        for (std::size_t lodIndex = 0; lodIndex < lowerLods.size(); ++lodIndex) {
            visual::Builder opaqueLod, transparentLod;
            VehicleVisualMetrics metricsLod{};
            buildVehicleVisualDynamic(vehicleConfig, vehicle, engine, surface, info, angles,
                                      opaqueLod, transparentLod, metricsLod, lowerLods[lodIndex]);
            checkBuilderVertices(opaqueLod, label + " dynamic opaque lod");
            checkBuilderVertices(transparentLod, label + " dynamic transparent lod");
            require(!opaqueLod.vertices.empty(), label + ": dynamic opaque LOD mesh is empty");
            const std::size_t count = opaqueLod.vertices.size() + transparentLod.vertices.size();
            require(count <= previous,
                    label + ": dynamic vertex count increases at lower LOD");
            require(std::isfinite(metricsLod.wheelCenterError) &&
                    metricsLod.wheelCenterError < 1e-5,
                    label + ": dynamic LOD wheel center error out of tolerance");
            (*dynamicCounts)[lodIndex + 1] = count;
            previous = count;
        }
        require((*dynamicCounts)[0] > (*dynamicCounts)[1] &&
                (*dynamicCounts)[1] > (*dynamicCounts)[2],
                label + ": dynamic LOD vertex counts do not strictly reduce");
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

    // Throttle and rotating pulley/flywheel hardware must respond to engine state
    // without altering the wheel-pose transforms.
    EngineState throttleState{};
    throttleState.throttle = 0.9;
    visual::Builder opaqueThrottle, transparentThrottle;
    VehicleVisualMetrics metricsThrottle{};
    buildVehicleVisualDynamic(vehicleConfig, vehicle, throttleState, surface, info, angles,
                              opaqueThrottle, transparentThrottle, metricsThrottle);
    require(opaqueThrottle.vertices.size() == opaqueB.vertices.size(),
            label + ": throttle animation changed dynamic vertex count");
    require(std::memcmp(opaqueThrottle.vertices.data(), opaqueB.vertices.data(),
                        opaqueThrottle.vertices.size() * sizeof(visual::Vtx)) != 0,
            label + ": throttle animation did not change dynamic geometry");

    EngineState rotatingState{};
    rotatingState.angle = 0.75;
    visual::Builder opaqueRotating, transparentRotating;
    VehicleVisualMetrics metricsRotating{};
    buildVehicleVisualDynamic(vehicleConfig, vehicle, rotatingState, surface, info, angles,
                              opaqueRotating, transparentRotating, metricsRotating);
    require(opaqueRotating.vertices.size() == opaqueB.vertices.size(),
            label + ": engine angle animation changed dynamic vertex count");
    require(std::memcmp(opaqueRotating.vertices.data(), opaqueB.vertices.data(),
                        opaqueRotating.vertices.size() * sizeof(visual::Vtx)) != 0,
            label + ": engine angle animation did not change dynamic geometry");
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
    visual::addBoltRow(b, {0.0f, 0.0f, 0.70f}, {0.24f, 0.0f, 0.70f}, {0, 0, 1}, 9,
                       0.007f, 0.007f, steel, steel, lod, 0.01f);
    visual::addThreadedCollar(b, {0.0f, 0.0f, 0.80f}, {0, 0, 1}, 0.030f, 0.060f,
                              0.003f, 6, steel, lod);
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
    double clearance;
    double bendRadius;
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
            {"v8", 8, 2, 0.0089956373, 0.0533535691},
            {"v8-single-intake", 8, 2, 0.0089956373, 0.0533535691},
            {"boxer6", 6, 2, 0.00434966385, 0.0552110688},
            {"inline4", 4, 1, 0.0115330666, 0.0463393594},
            {"inline6", 6, 2, 0.0114318654, 0.0460835879},
        }};
        const std::array<DriveLayout, 3> layouts{{
            DriveLayout::allWheelDrive,
            DriveLayout::rearWheelDrive,
            DriveLayout::frontWheelDrive,
        }};

        std::array<std::size_t, 5> awdPartCounts{}, awdStaticCounts{};
        for (std::size_t presetIndex = 0; presetIndex < presets.size(); ++presetIndex) {
            const auto& preset = presets[presetIndex];
            const EngineConfig engineConfig = loadConfig(configsDir / (std::string(preset.name) + ".json"));
            const std::size_t expectedCylinders = geometry(engineConfig).size();
            std::array<std::size_t, 3> layoutPartCounts{};
            std::array<std::size_t, 3> layoutStaticCounts{};
            std::array<std::size_t, 3> layoutDynamicCounts{};
            for (std::size_t layoutIndex = 0; layoutIndex < layouts.size(); ++layoutIndex) {
                const DriveLayout layout = layouts[layoutIndex];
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
                    require(std::abs(metricsLodA.headerClearance - preset.clearance) < 1e-8 &&
                            std::abs(metricsLodA.headerBendRadius - preset.bendRadius) < 1e-8,
                            lodLabel + ": header metrics changed from Phase 0 baseline");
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
                require(caliperCounts[0] > caliperCounts[1] && caliperCounts[1] > caliperCounts[2],
                        label + ": caliper LOD vertex counts do not strictly reduce");

                std::array<std::size_t, 3> dynamicCounts{};
                const VehicleVisualMetrics dynamic = checkDynamicBuild(
                    layoutPreset.vehicle, info, label, &dynamicCounts);
                layoutPartCounts[layoutIndex] = parts.size();
                layoutStaticCounts[layoutIndex] = staticCounts[0];
                layoutDynamicCounts[layoutIndex] = dynamicCounts[0];
                if (layout == DriveLayout::allWheelDrive) {
                    awdPartCounts[presetIndex] = parts.size();
                    awdStaticCounts[presetIndex] = staticCounts[0];
                }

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
                          << " lod_wheel=" << wheelCounts[0] << "/" << wheelCounts[1]
                          << "/" << wheelCounts[2]
                          << " lod_caliper=" << caliperCounts[0] << "/" << caliperCounts[1]
                          << "/" << caliperCounts[2]
                          << " lod_tire=" << tireCounts[0] << "/" << tireCounts[1]
                          << "/" << tireCounts[2]
                          << " lod_dynamic=" << dynamicCounts[0] << "/" << dynamicCounts[1]
                          << "/" << dynamicCounts[2]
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
            // Layout consistency: driven hardware follows driven axles and the
            // propshaft hardware is omitted for RWD. Layout order is AWD/RWD/FWD.
            require(layoutPartCounts[0] - layoutPartCounts[2] == 21,
                    std::string(preset.name) +
                    ": AWD/FWD part count difference does not match driven rear axle and diff cover");
            require(layoutPartCounts[0] - layoutPartCounts[1] == 28,
                    std::string(preset.name) +
                    ": AWD/RWD part count difference does not match driven front axle, propshaft and diff cover");
            require(layoutStaticCounts[0] > layoutStaticCounts[2] &&
                    layoutStaticCounts[2] > layoutStaticCounts[1],
                    std::string(preset.name) +
                    ": static vertex counts do not follow AWD > FWD > RWD layout hardware");
            require(layoutDynamicCounts[0] > layoutDynamicCounts[2] &&
                    layoutDynamicCounts[2] > layoutDynamicCounts[1],
                    std::string(preset.name) +
                    ": dynamic vertex counts do not follow AWD > FWD > RWD driven shafts");
        }
        // New engine-bay details must scale with cylinder count and engine type
        // (presets: v8, v8-single-intake, boxer6, inline4, inline6).
        require(awdPartCounts[0] > awdPartCounts[2] &&
                awdPartCounts[2] > awdPartCounts[3] &&
                awdPartCounts[4] > awdPartCounts[3],
                "part descriptor count does not scale with cylinder count");
        require(awdPartCounts[0] > awdPartCounts[1],
                "dual-branch V8 descriptor count does not exceed single-intake V8");
        require(awdStaticCounts[0] > awdStaticCounts[1] &&
                awdStaticCounts[0] > awdStaticCounts[4] &&
                awdStaticCounts[2] > awdStaticCounts[3] &&
                awdStaticCounts[4] > awdStaticCounts[3],
                "static engine-bay geometry does not scale with cylinders/branches");
        std::cout << "Visual model validation passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "kinetra_visual_tests failed: " << error.what() << '\n';
        return 1;
    }
}
