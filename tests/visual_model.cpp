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
#include <limits>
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
        "steering_rack_mounts", "steering_pinion_tower", "steering_rack_bar",
        "steering_rack_end_rod_fl", "steering_rack_end_rod_fr",
        "steering_rack_inner_joint_fl", "steering_rack_inner_joint_fr",
        "steering_rack_boot_clamp_fl", "steering_rack_boot_clamp_fr",
        "steering_pinion", "steering_intermediate_shaft",
        "steering_column_shroud", "steering_column_bearing_support",
        "steering_firewall_grommet", "steering_firewall_bracket",
        "steering_wheel_rim", "steering_wheel_grips", "steering_wheel_top_marker",
        "steering_wheel_spokes", "steering_wheel_hub", "steering_wheel_center_cap",
        "steering_wheel_bolts", "steering_shift_paddle_left", "steering_shift_paddle_right",
        "exhaust_header_0", "exhaust_tailpipe_0",
        "transaxle_case", "front_differential", "rear_differential",
        "frame_tunnel_left", "frame_tunnel_right",
        "frame_a_pillar_left", "frame_a_pillar_right",
        "frame_c_pillar_left", "frame_c_pillar_right",
        "frame_roof_rail_left", "frame_roof_rail_right",
        "frame_roof_header_front", "frame_roof_header_rear",
        "frame_dash_crossmember", "frame_firewall_header",
        "frame_front_sill_transition_left", "frame_front_sill_transition_right",
        "frame_front_bay_post_left", "frame_front_bay_post_right",
        "frame_front_cowl_cross", "frame_front_rail_left", "frame_front_rail_right",
        "frame_front_upper_rail_left", "frame_front_upper_rail_right",
        "frame_front_crash_box_left", "frame_front_crash_box_right",
        "frame_front_bumper_beam", "frame_front_rack_cross",
        "frame_front_cooling_cross", "frame_front_crash_cross",
        "frame_rear_sill_transition_left", "frame_rear_sill_transition_right",
        "frame_rear_bay_post_left", "frame_rear_bay_post_right",
        "frame_rear_cowl_cross", "frame_rear_rail_left", "frame_rear_rail_right",
        "frame_rear_upper_rail_left", "frame_rear_upper_rail_right",
        "frame_rear_engine_post_left", "frame_rear_engine_post_right",
        "frame_engine_mount_arm_left", "frame_engine_mount_arm_right",
        "frame_rear_crash_box_left", "frame_rear_crash_box_right",
        "frame_rear_bumper_beam", "floor_crossmember_mid",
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
    requireParent("frame_front_crash_box_left", "frame_front_cradle");
    requireParent("frame_rear_bumper_beam", "frame_rear_cradle");
    requireParent("frame_roof_rail_left", "frame_main");
    requireParent("frame_tunnel_right", "frame_main");
    requireParent("frame_front_rail_left", "frame_front_cradle");
    requireParent("frame_rear_rail_right", "frame_rear_cradle");
    requireParent("frame_engine_mount_arm_left", "frame_rear_cradle");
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
    requireParent("steering_rack_boot_fl", "steering_rack");
    requireParent("steering_rack_housing", "steering_rack");
    requireParent("steering_rack_mounts", "frame_front_rack_cross");
    requireParent("steering_pinion_tower", "steering_rack_housing");
    requireParent("steering_rack_bar", "steering_rack");
    requireParent("steering_rack_end_rod_fl", "steering_rack");
    requireParent("steering_rack_end_rod_fr", "steering_rack");
    requireParent("steering_rack_inner_joint_fl", "steering_rack");
    requireParent("steering_rack_inner_joint_fr", "steering_rack");
    requireParent("steering_rack_boot_clamp_fl", "steering_rack_boot_fl");
    requireParent("steering_rack_boot_clamp_fr", "steering_rack_boot_fr");
    requireParent("steering_pinion", "steering_rack_housing");
    requireParent("steering_universal_joint_rack", "steering_pinion");
    requireParent("steering_intermediate_shaft", "steering_universal_joint_rack");
    requireParent("steering_universal_joint_cabin", "steering_intermediate_shaft");
    requireParent("steering_column_shaft", "steering_universal_joint_cabin");
    requireParent("steering_column_tube", "frame_dash_crossmember");
    requireParent("steering_column_shroud", "steering_column_tube");
    requireParent("steering_column_bearing_support", "frame_dash_crossmember");
    requireParent("steering_firewall_grommet", "frame_dash_crossmember");
    requireParent("steering_firewall_bracket", "frame_dash_crossmember");
    requireParent("steering_wheel_rim", "steering_wheel");
    requireParent("steering_wheel_grips", "steering_wheel_rim");
    requireParent("steering_wheel_top_marker", "steering_wheel_rim");
    requireParent("steering_wheel_spokes", "steering_wheel");
    requireParent("steering_wheel_hub", "steering_wheel");
    requireParent("steering_wheel_center_cap", "steering_wheel_hub");
    requireParent("steering_wheel_bolts", "steering_wheel_hub");
    requireParent("steering_shift_paddle_left", "steering_wheel");
    requireParent("steering_shift_paddle_right", "steering_wheel");
    requireParent("steering_link_fl", "steering_rack");
    requireParent("steering_link_fr", "steering_rack");
    requireParent("steering_link_rl", "frame_rear_cradle");
    requireParent("steering_link_rr", "frame_rear_cradle");
    requireParent("steering_tie_rod_end_fl", "steering_link_fl");
    requireParent("steering_tie_rod_adjuster_fl", "steering_link_fl");
    requireParent("steering_tie_rod_end_rr", "steering_link_rr");
    require(countPrefix(parts, "steering_") == 45,
            label + ": steering mechanism descriptor count mismatch");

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
    for (std::string_view id : {
             "steering_rack_bar", "steering_rack_end_rod_fl", "steering_rack_end_rod_fr",
             "steering_rack_inner_joint_fl", "steering_rack_inner_joint_fr",
             "steering_rack_boot_fl", "steering_rack_boot_fr",
             "steering_rack_boot_clamp_fl", "steering_rack_boot_clamp_fr",
             "steering_pinion", "steering_universal_joint_rack",
             "steering_intermediate_shaft", "steering_universal_joint_cabin",
             "steering_column_shaft", "steering_wheel", "steering_wheel_rim",
             "steering_wheel_grips", "steering_wheel_top_marker",
             "steering_wheel_spokes", "steering_wheel_hub",
             "steering_wheel_center_cap", "steering_wheel_bolts",
             "steering_shift_paddle_left", "steering_shift_paddle_right",
             "steering_link_fl", "steering_link_fr", "steering_link_rl", "steering_link_rr",
             "steering_tie_rod_end_fl", "steering_tie_rod_end_fr",
             "steering_tie_rod_end_rl", "steering_tie_rod_end_rr",
             "steering_tie_rod_adjuster_fl", "steering_tie_rod_adjuster_fr",
             "steering_tie_rod_adjuster_rl", "steering_tie_rod_adjuster_rr"}) {
        requireAnimatedRotation(id);
    }
    for (std::string_view id : {
             "steering_rack", "steering_rack_housing", "steering_rack_mounts",
             "steering_pinion_tower", "steering_column_tube", "steering_column_shroud",
             "steering_column_bearing_support", "steering_firewall_grommet",
             "steering_firewall_bracket"}) {
        const auto it = std::find_if(parts.begin(), parts.end(),
            [&](const VisualPartDescriptor& part) { return part.id == id; });
        require(it != parts.end(), label + ": missing fixed steering part " + std::string(id));
        require(!it->animated, label + ": fixed steering part must be static: " + std::string(id));
    }
    {
        const auto wheel = std::find_if(parts.begin(), parts.end(),
            [&](const VisualPartDescriptor& part) { return part.id == "steering_wheel"; });
        const auto marker = std::find_if(parts.begin(), parts.end(),
            [&](const VisualPartDescriptor& part) { return part.id == "steering_wheel_top_marker"; });
        const auto leftPaddle = std::find_if(parts.begin(), parts.end(),
            [&](const VisualPartDescriptor& part) { return part.id == "steering_shift_paddle_left"; });
        const auto rightPaddle = std::find_if(parts.begin(), parts.end(),
            [&](const VisualPartDescriptor& part) { return part.id == "steering_shift_paddle_right"; });
        require(wheel != parts.end() && marker != parts.end() &&
                leftPaddle != parts.end() && rightPaddle != parts.end(),
                label + ": missing steering wheel neutral-orientation parts");
        const float axisLength = std::sqrt(wheel->axis[0] * wheel->axis[0] +
                                           wheel->axis[1] * wheel->axis[1] +
                                           wheel->axis[2] * wheel->axis[2]);
        require(std::abs(axisLength - 1.0f) < 1e-4f,
                label + ": steering wheel rotation axis is not unit length");
        require(marker->pivot[2] - wheel->pivot[2] > 0.12f &&
                std::abs(marker->pivot[1] - wheel->pivot[1]) < 1e-3f,
                label + ": steering wheel top marker is not at neutral 12 o'clock");
        require(leftPaddle->pivot[1] > wheel->pivot[1] &&
                rightPaddle->pivot[1] < wheel->pivot[1],
                label + ": shift paddles are not on left/right sides at neutral");
        for (const auto* part : {&(*marker), &(*leftPaddle), &(*rightPaddle)}) {
            const float dotAxis = (part->axis[0] * wheel->axis[0] +
                                   part->axis[1] * wheel->axis[1] +
                                   part->axis[2] * wheel->axis[2]);
            require(std::abs(dotAxis - 1.0f) < 1e-4f,
                    label + ": steering sub-part axis differs from wheel axis: " + part->id);
        }
    }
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

using visual::V3;
using visual::dot;
using visual::cross;
using visual::length;
using visual::unit;

double rotationCos(const visual::M4& m) {
    return std::clamp((static_cast<double>(m.m[0]) + m.m[5] + m.m[10] - 1.0) * 0.5,
                      -1.0, 1.0);
}

visual::V3 rotationAntiVector(const visual::M4& m) {
    return {m.m[6] - m.m[9], m.m[8] - m.m[2], m.m[1] - m.m[4]};
}

double signedRotationAngle(const visual::M4& m, visual::V3 axis) {
    const double c = rotationCos(m);
    const double s = 0.5 * static_cast<double>(dot(axis, rotationAntiVector(m)));
    return std::atan2(s, c);
}

double unsignedRotationAngle(const visual::M4& m) {
    const double c = rotationCos(m);
    const double s = 0.5 * static_cast<double>(length(rotationAntiVector(m)));
    return std::atan2(s, c);
}

bool isIdentityTransform(const visual::M4& m, double tolerance = 1e-6) {
    const visual::M4 identity = visual::M4::identity();
    for (int i = 0; i < 16; ++i)
        if (std::abs(static_cast<double>(m.m[i]) - identity.m[i]) > tolerance)
            return false;
    return true;
}

bool isIdentityRotation(const visual::M4& m, double tolerance = 1e-5) {
    const double offDiag = std::abs(m.m[1]) + std::abs(m.m[2]) + std::abs(m.m[4]) +
                           std::abs(m.m[6]) + std::abs(m.m[8]) + std::abs(m.m[9]);
    return std::abs(m.m[0] - 1.0f) < tolerance &&
           std::abs(m.m[5] - 1.0f) < tolerance &&
           std::abs(m.m[10] - 1.0f) < tolerance && offDiag < tolerance;
}

double maxMatrixDelta(const visual::M4& a, const visual::M4& b) {
    double delta = 0.0;
    for (int i = 0; i < 16; ++i)
        delta = std::max(delta, std::abs(static_cast<double>(a.m[i]) - b.m[i]));
    return delta;
}

VehicleState steeringTestState(const VehicleConfig& cfg, double steerAngle,
                               double frontLeft, double frontRight) {
    VehicleState state;
    state.orientation = Quat::identity();
    state.z = cfg.cgHeight;
    for (double& height : state.wheelHeight) height = cfg.tire.radius - 0.018;
    state.steerAngle = steerAngle;
    state.wheelSteerAngle = {frontLeft, frontRight, 0.0, 0.0};
    return state;
}

void checkSteeringKinematics(const VehicleConfig& cfg, const VisualEngineInfo& info,
                             const std::string& label) {
    const EngineState engine{};
    Track::Surface surface;
    surface.height = 0.0;
    surface.normalX = 0.0;
    surface.normalY = 0.0;
    surface.normalZ = 1.0;
    const std::array<double, 4> wheelAngles{0.1, 0.2, 0.3, 0.4};

    struct Build {
        visual::Builder opaque;
        visual::Builder transparent;
        VehicleVisualMetrics metrics;
        VehicleState state;
    };
    const auto build = [&](VehicleState state, const std::string& tag) {
        Build result;
        result.state = state;
        buildVehicleVisualDynamic(cfg, state, engine, surface, info, wheelAngles,
                                  result.opaque, result.transparent, result.metrics);
        checkBuilderVertices(result.opaque, label + " steering " + tag + " opaque");
        checkBuilderVertices(result.transparent, label + " steering " + tag + " transparent");
        require(!result.opaque.vertices.empty(),
                label + ": steering dynamic mesh is empty for " + tag);
        require(finiteM4(result.metrics.steeringWheelTransform) &&
                finiteM4(result.metrics.steeringColumnTransform) &&
                finiteM4(result.metrics.steeringIntermediateTransform) &&
                finiteM4(result.metrics.steeringPinionTransform) &&
                finiteM4(result.metrics.steeringRackTransform),
                label + ": nonfinite steering transform for " + tag);
        for (std::size_t i = 0; i < 2; ++i) {
            require(finiteV3(result.metrics.steeringInnerTieRod[i]) &&
                    finiteV3(result.metrics.steeringOuterTieRod[i]),
                    label + ": nonfinite steering tie-rod point for " + tag);
        }
        require(std::isfinite(result.metrics.steeringWheelAngle) &&
                std::isfinite(result.metrics.steeringRatio) &&
                std::isfinite(result.metrics.rackTravel),
                label + ": nonfinite steering scalar metric for " + tag);
        return result;
    };

    const Build zero = build(steeringTestState(cfg, 0.0, 0.0, 0.0), "zero");
    const Build plus = build(steeringTestState(cfg, 0.2, 0.205, 0.195), "plus");
    const Build minus = build(steeringTestState(cfg, -0.2, -0.205, -0.195), "minus");
    const Build plusRepeat = build(steeringTestState(cfg, 0.2, 0.205, 0.195), "plus-repeat");
    requireIdenticalBuilder(plus.opaque, plusRepeat.opaque, label + " steering plus opaque");
    requireIdenticalBuilder(plus.transparent, plusRepeat.transparent,
                            label + " steering plus transparent");
    require(maxMatrixDelta(plus.metrics.steeringWheelTransform,
                           plusRepeat.metrics.steeringWheelTransform) == 0.0 &&
            maxMatrixDelta(plus.metrics.steeringPinionTransform,
                           plusRepeat.metrics.steeringPinionTransform) == 0.0 &&
            maxMatrixDelta(plus.metrics.steeringRackTransform,
                           plusRepeat.metrics.steeringRackTransform) == 0.0 &&
            plus.metrics.steeringWheelAngle == plusRepeat.metrics.steeringWheelAngle &&
            plus.metrics.rackTravel == plusRepeat.metrics.rackTravel,
            label + ": steering transforms are not deterministic");
    require(plus.opaque.vertices.size() == zero.opaque.vertices.size() &&
            minus.opaque.vertices.size() == zero.opaque.vertices.size(),
            label + ": steering angle changed dynamic vertex count");
    require(std::memcmp(zero.opaque.vertices.data(), plus.opaque.vertices.data(),
                        zero.opaque.vertices.size() * sizeof(visual::Vtx)) != 0,
            label + ": nonzero steering angle did not change dynamic geometry");
    require(std::memcmp(plus.opaque.vertices.data(), minus.opaque.vertices.data(),
                        plus.opaque.vertices.size() * sizeof(visual::Vtx)) != 0,
            label + ": opposite steering angles produced identical geometry");

    // Neutral state: no rotation/translation, neutral top marker at 12 o'clock.
    require(isIdentityTransform(zero.metrics.steeringWheelTransform) &&
            isIdentityTransform(zero.metrics.steeringColumnTransform) &&
            isIdentityTransform(zero.metrics.steeringIntermediateTransform) &&
            isIdentityTransform(zero.metrics.steeringPinionTransform) &&
            isIdentityTransform(zero.metrics.steeringRackTransform),
            label + ": steering transforms are not identity at zero steer");
    require(std::abs(zero.metrics.steeringWheelAngle) < 1e-9 &&
            std::abs(zero.metrics.rackTravel) < 1e-9,
            label + ": zero steer has nonzero wheel angle or rack travel");

    // Steering ratio and rack gearing: +steer turns the wheel/rack one way, -steer the other.
    require(plus.metrics.steeringRatio >= 14.0 && plus.metrics.steeringRatio <= 16.0,
            label + ": visual steering ratio is outside realistic 14-16 range");
    require(std::abs(plus.metrics.steeringWheelAngle -
                     0.2 * plus.metrics.steeringRatio) < 1e-4 &&
            std::abs(minus.metrics.steeringWheelAngle +
                     0.2 * minus.metrics.steeringRatio) < 1e-4,
            label + ": steering wheel rotation is not proportional to steer angle");
    require(plus.metrics.steeringWheelAngle > 0.0 && minus.metrics.steeringWheelAngle < 0.0,
            label + ": opposite steer signs do not reverse wheel rotation");
    require(std::abs(plus.metrics.rackTravel - 0.2 * 0.105) < 1e-4 &&
            std::abs(minus.metrics.rackTravel + 0.2 * 0.105) < 1e-4,
            label + ": rack translation is not proportional to steer angle");
    require(plus.metrics.rackTravel > 0.0 && minus.metrics.rackTravel < 0.0,
            label + ": opposite steer signs do not reverse rack translation");

    // Rigid transform rotation/translation checks.
    const visual::V3 wheelAxis = plus.metrics.steeringWheelAxis;
    require(std::abs(length(wheelAxis) - 1.0f) < 1e-4f,
            label + ": steering wheel axis is not unit length");
    const double plusWheelRot = signedRotationAngle(plus.metrics.steeringWheelTransform, wheelAxis);
    const double minusWheelRot = signedRotationAngle(minus.metrics.steeringWheelTransform,
                                                     minus.metrics.steeringWheelAxis);
    require(std::abs(plusWheelRot - plus.metrics.steeringWheelAngle) < 1e-4 &&
            std::abs(minusWheelRot - minus.metrics.steeringWheelAngle) < 1e-4,
            label + ": steering wheel transform rotation does not match wheel angle");
    require(maxMatrixDelta(plus.metrics.steeringWheelTransform,
                           zero.metrics.steeringWheelTransform) > 1e-3 &&
            maxMatrixDelta(plus.metrics.steeringColumnTransform,
                           zero.metrics.steeringColumnTransform) > 1e-3 &&
            maxMatrixDelta(plus.metrics.steeringWheelTransform,
                           minus.metrics.steeringWheelTransform) > 1e-3 &&
            maxMatrixDelta(plus.metrics.steeringColumnTransform,
                           minus.metrics.steeringColumnTransform) > 1e-3,
            label + ": steering wheel/column transforms did not change with steer");
    for (int entry : {0, 1, 2, 4, 5, 6, 8, 9, 10}) {
        require(std::abs(plus.metrics.steeringWheelTransform.m[entry] -
                         plus.metrics.steeringColumnTransform.m[entry]) < 1e-5,
                label + ": upper column shaft rotation differs from steering wheel rotation");
    }
    const visual::V3 pinionAxis{0.0f, 0.0f, 1.0f};
    require(std::abs(signedRotationAngle(plus.metrics.steeringPinionTransform, pinionAxis) -
                     plus.metrics.steeringWheelAngle) < 1e-4 &&
            std::abs(signedRotationAngle(minus.metrics.steeringPinionTransform, pinionAxis) -
                     minus.metrics.steeringWheelAngle) < 1e-4,
            label + ": pinion rotation does not match proportional steering wheel rotation");
    require(maxMatrixDelta(plus.metrics.steeringPinionTransform, zero.metrics.steeringPinionTransform) > 1e-3 &&
            maxMatrixDelta(plus.metrics.steeringPinionTransform, minus.metrics.steeringPinionTransform) > 1e-3,
            label + ": pinion transform did not change with steer");
    require(std::abs(unsignedRotationAngle(plus.metrics.steeringIntermediateTransform) -
                     std::abs(plus.metrics.steeringWheelAngle)) < 1e-4 &&
            std::abs(unsignedRotationAngle(minus.metrics.steeringIntermediateTransform) -
                     std::abs(minus.metrics.steeringWheelAngle)) < 1e-4,
            label + ": intermediate shaft rotation is not proportional to wheel angle");
    require(dot(rotationAntiVector(plus.metrics.steeringWheelTransform),
                rotationAntiVector(minus.metrics.steeringWheelTransform)) < 0.0,
            label + ": opposite steering signs do not reverse wheel transform rotation");
    require(isIdentityRotation(plus.metrics.steeringRackTransform) &&
            isIdentityRotation(minus.metrics.steeringRackTransform),
            label + ": rack transform contains unexpected rotation");
    require(std::abs(plus.metrics.steeringRackTransform.m[12]) < 1e-6f &&
            std::abs(plus.metrics.steeringRackTransform.m[14]) < 1e-6f &&
            std::abs(plus.metrics.steeringRackTransform.m[13] - plus.metrics.rackTravel) < 1e-5f &&
            std::abs(minus.metrics.steeringRackTransform.m[13] - minus.metrics.rackTravel) < 1e-5f,
            label + ": rack transform translation does not match rack travel");

    // Inner tie-rod endpoints follow the rack translation; outer endpoints stay
    // attached to the steering uprights for every steering state.
    for (std::size_t i = 0; i < 2; ++i) {
        const double neutralY = zero.metrics.steeringInnerTieRod[i].y;
        require(std::abs(plus.metrics.steeringInnerTieRod[i].x -
                         zero.metrics.steeringInnerTieRod[i].x) < 1e-5f &&
                std::abs(plus.metrics.steeringInnerTieRod[i].z -
                         zero.metrics.steeringInnerTieRod[i].z) < 1e-5f &&
                std::abs(minus.metrics.steeringInnerTieRod[i].x -
                         zero.metrics.steeringInnerTieRod[i].x) < 1e-5f &&
                std::abs(minus.metrics.steeringInnerTieRod[i].z -
                         zero.metrics.steeringInnerTieRod[i].z) < 1e-5f,
                label + ": inner tie-rod endpoint left the rack axis");
        require(std::abs((plus.metrics.steeringInnerTieRod[i].y - neutralY) -
                         plus.metrics.rackTravel) < 1e-5f &&
                std::abs((minus.metrics.steeringInnerTieRod[i].y - neutralY) -
                         minus.metrics.rackTravel) < 1e-5f,
                label + ": inner tie-rod endpoint does not follow rack travel");
    }
    const auto checkOuterTies = [&](const Build& b, const char* tag) {
        const visual::V3 carPos{static_cast<float>(b.state.x),
                                static_cast<float>(b.state.y),
                                static_cast<float>(b.state.z)};
        for (std::size_t i = 0; i < 2; ++i) {
            const float sign = i == 0 ? 1.0f : -1.0f;
            const visual::V3 localTie{0.075f, -sign * 0.100f, -0.025f};
            const visual::V3 expected =
                transformPoint(b.metrics.uprightTransforms[i], localTie) - carPos;
            const double error = static_cast<double>(length(b.metrics.steeringOuterTieRod[i] - expected));
            require(error < 1e-4, label + ": outer tie-rod " + tag +
                    " endpoint detached from upright (error " + std::to_string(error) + ")");
        }
    };
    checkOuterTies(zero, "zero");
    checkOuterTies(plus, "plus");
    checkOuterTies(minus, "minus");
    require(length(plus.metrics.steeringOuterTieRod[0] - zero.metrics.steeringOuterTieRod[0]) > 1e-3f &&
            length(minus.metrics.steeringOuterTieRod[0] - zero.metrics.steeringOuterTieRod[0]) > 1e-3f &&
            length(plus.metrics.steeringOuterTieRod[0] - minus.metrics.steeringOuterTieRod[0]) > 1e-3f,
            label + ": outer tie-rod endpoint did not move with steer/upright");

    // Nonzero per-wheel steer angle with zero bicycle input (bump-steer/toe
    // case) keeps the rack/wheel centered while outer joints follow the uprights.
    const Build toeOnly = build(steeringTestState(cfg, 0.0, 0.03, -0.03), "toe-only");
    require(isIdentityTransform(toeOnly.metrics.steeringWheelTransform) &&
            isIdentityTransform(toeOnly.metrics.steeringPinionTransform) &&
            isIdentityTransform(toeOnly.metrics.steeringRackTransform) &&
            std::abs(toeOnly.metrics.rackTravel) < 1e-9,
            label + ": per-wheel toe angle moved the rack/wheel with zero steer");
    checkOuterTies(toeOnly, "toe-only");
    require(length(toeOnly.metrics.steeringOuterTieRod[0] -
                   zero.metrics.steeringOuterTieRod[0]) > 1e-4f &&
            length(toeOnly.metrics.steeringOuterTieRod[1] -
                   zero.metrics.steeringOuterTieRod[1]) > 1e-4f,
            label + ": nonzero wheelSteerAngle did not move outer tie-rod endpoints");

    // Proportional continuity and safe clamping at/above full lock.
    const Build nearLockA = build(steeringTestState(cfg, 0.540, 0.540, 0.540), "lock-a");
    const Build nearLockB = build(steeringTestState(cfg, 0.550, 0.550, 0.550), "lock-b");
    require(std::abs((nearLockB.metrics.steeringWheelAngle - nearLockA.metrics.steeringWheelAngle) -
                     0.010 * nearLockA.metrics.steeringRatio) < 1e-4 &&
            std::abs((nearLockB.metrics.rackTravel - nearLockA.metrics.rackTravel) - 0.010 * 0.105) < 1e-4,
            label + ": steering kinematics are discontinuous near full lock");
    const Build clamped = build(steeringTestState(cfg, 3.0, 3.0, 3.0), "clamped");
    require(std::abs(clamped.metrics.steeringWheelAngle) <=
                static_cast<double>(cfg.maxSteerAngle) * 1.05 * clamped.metrics.steeringRatio + 1e-3 &&
            std::abs(clamped.metrics.rackTravel) <=
                static_cast<double>(cfg.maxSteerAngle) * 1.05 * 0.105 + 1e-3,
            label + ": out-of-range steer angle was not clamped safely");

    const double outerError = [&]() {
        const visual::V3 carPos{static_cast<float>(plus.state.x),
                                static_cast<float>(plus.state.y),
                                static_cast<float>(plus.state.z)};
        double maxError = 0.0;
        for (std::size_t i = 0; i < 2; ++i) {
            const float sign = i == 0 ? 1.0f : -1.0f;
            const visual::V3 expected = transformPoint(
                plus.metrics.uprightTransforms[i], {0.075f, -sign * 0.100f, -0.025f}) - carPos;
            maxError = std::max(maxError, static_cast<double>(
                length(plus.metrics.steeringOuterTieRod[i] - expected)));
        }
        return maxError;
    }();
    std::cout << "[PASS] steering " << std::setw(17) << std::left << label << std::right
              << " ratio=" << plus.metrics.steeringRatio
              << " wheel_angle_deg=" << plus.metrics.steeringWheelAngle * 180.0 / 3.141592653589793
              << " rack_travel_mm=" << plus.metrics.rackTravel * 1000.0
              << " inner_follow_mm=" <<
                     ((plus.metrics.steeringInnerTieRod[0].y - zero.metrics.steeringInnerTieRod[0].y) * 1000.0)
              << " outer_error_m=" << outerError << '\n';
}

struct BoxClosest {
    float distance{};
    V3 memberPoint{};
    V3 boxPoint{};
};

BoxClosest segmentBoxClosest(V3 a, V3 b, V3 lo, V3 hi) {
    const auto clampPoint = [&](V3 p) {
        return V3{std::clamp(p.x, lo.x, hi.x), std::clamp(p.y, lo.y, hi.y),
                  std::clamp(p.z, lo.z, hi.z)};
    };
    const auto evaluate = [&](float t) {
        const V3 p = a + (b - a) * t;
        const V3 q = clampPoint(p);
        return length(p - q);
    };
    const float phi = 0.61803398875f;
    float left = 0.0f, right = 1.0f;
    float x1 = right - phi * (right - left);
    float x2 = left + phi * (right - left);
    float f1 = evaluate(x1), f2 = evaluate(x2);
    for (int i = 0; i < 48; ++i) {
        if (f1 <= f2) {
            right = x2;
            x2 = x1;
            f2 = f1;
            x1 = right - phi * (right - left);
            f1 = evaluate(x1);
        } else {
            left = x1;
            x1 = x2;
            f1 = f2;
            x2 = left + phi * (right - left);
            f2 = evaluate(x2);
        }
    }
    float bestT = 0.5f * (left + right);
    float best = evaluate(bestT);
    for (float t : {0.0f, 1.0f}) {
        const float d = evaluate(t);
        if (d < best) { best = d; bestT = t; }
    }
    const V3 p = a + (b - a) * bestT;
    return {best, p, clampPoint(p)};
}

std::pair<V3, V3> closestPointsSegments(V3 p1, V3 q1, V3 p2, V3 q2) {
    const V3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
    const float a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
    const float eps = 1e-12f;
    float s = 0.0f, t = 0.0f;
    if (a <= eps && e <= eps) return {p1, p2};
    if (a <= eps) {
        s = 0.0f;
        t = std::clamp(f / e, 0.0f, 1.0f);
    } else {
        const float c = dot(d1, r);
        if (e <= eps) {
            t = 0.0f;
            s = std::clamp(-c / a, 0.0f, 1.0f);
        } else {
            const float b = dot(d1, d2);
            const float denom = a * e - b * b;
            s = denom != 0.0f ? std::clamp((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
            t = (b * s + f) / e;
            if (t < 0.0f) {
                t = 0.0f;
                s = std::clamp(-c / a, 0.0f, 1.0f);
            } else if (t > 1.0f) {
                t = 1.0f;
                s = std::clamp((b - c) / a, 0.0f, 1.0f);
            }
        }
    }
    return {p1 + d1 * s, p2 + d2 * t};
}

float memberSupportRadius(const VehicleFrameMember& member, V3 direction) {
    if (member.shape == VehicleFrameMemberShape::tube) return member.width * 0.5f;
    const V3 dir = unit(direction);
    const V3 axis = unit(member.end - member.start);
    const V3 lateral = unit(cross(std::abs(axis.z) > 0.92f ? V3{0, 1, 0} : V3{0, 0, 1}, axis));
    const V3 vertical = cross(axis, lateral);
    return std::abs(dot(dir, lateral)) * member.width * 0.5f +
           std::abs(dot(dir, vertical)) * member.height * 0.5f;
}

float memberZoneClearance(const VehicleFrameMember& member,
                          const VehicleFrameClearanceZone& zone) {
    if (zone.kind == VehicleFrameClearanceKind::box) {
        const BoxClosest closest = segmentBoxClosest(member.start, member.end,
                                                      zone.min, zone.max);
        if (closest.distance <= 1e-6f) return -0.001f;
        const V3 direction = unit(closest.memberPoint - closest.boxPoint);
        return closest.distance - memberSupportRadius(member, direction);
    }
    const auto [memberPoint, zonePoint] = closestPointsSegments(
        member.start, member.end, zone.a, zone.b);
    const V3 delta = memberPoint - zonePoint;
    const float distance = length(delta);
    if (distance <= 1e-6f) return -1.0f;
    const V3 direction = delta * (1.0f / distance);
    return distance - zone.radius - memberSupportRadius(member, direction);
}

void checkFrameSpec(const VehicleConfig& cfg, const VisualEngineInfo& info,
                    const std::vector<VisualPartDescriptor>& parts,
                    const std::vector<std::string>& materialIds,
                    const std::string& label, bool printSummary) {
    const VehicleFrameSpec spec = vehicleFrameSpec(cfg, info);
    require(!spec.nodes.empty() && !spec.members.empty(),
            label + ": frame spec is empty");
    require(!spec.clearanceZones.empty(), label + ": frame clearance zones are empty");
    require(spec.rootNode >= 0 &&
            spec.rootNode < static_cast<int>(spec.nodes.size()),
            label + ": invalid frame root node");

    std::unordered_set<std::string> nodeIds;
    for (const auto& node : spec.nodes) {
        require(!node.id.empty(), label + ": empty frame node id");
        require(nodeIds.insert(node.id).second, label + ": duplicate frame node id " + node.id);
        require(finiteV3(node.position), label + ": nonfinite frame node " + node.id);
    }
    std::unordered_set<std::string> memberIds;
    std::unordered_set<std::string> partIds;
    for (const auto& part : parts) partIds.insert(part.id);
    std::unordered_set<std::string> materials(materialIds.begin(), materialIds.end());
    std::vector<std::vector<int>> adjacency(spec.nodes.size());
    for (const auto& member : spec.members) {
        require(!member.id.empty(), label + ": empty frame member id");
        require(memberIds.insert(member.id).second,
                label + ": duplicate frame member id " + member.id);
        require(member.nodeA >= 0 && member.nodeB >= 0 &&
                member.nodeA < static_cast<int>(spec.nodes.size()) &&
                member.nodeB < static_cast<int>(spec.nodes.size()) &&
                member.nodeA != member.nodeB,
                label + ": member " + member.id + " has invalid node indices");
        const V3 nodeA = spec.nodes[static_cast<std::size_t>(member.nodeA)].position;
        const V3 nodeB = spec.nodes[static_cast<std::size_t>(member.nodeB)].position;
        const auto close = [](V3 a, V3 b) {
            return std::abs(a.x - b.x) <= 1e-6f && std::abs(a.y - b.y) <= 1e-6f &&
                   std::abs(a.z - b.z) <= 1e-6f;
        };
        require(close(member.start, nodeA) && close(member.end, nodeB),
                label + ": member " + member.id + " endpoints do not match declared nodes");
        const float len = length(member.end - member.start);
        require(std::isfinite(len) && len > 0.02f,
                label + ": member " + member.id + " has invalid length");
        require(std::isfinite(member.width) && std::isfinite(member.height) &&
                std::isfinite(member.bevel) && member.width > 0.0f &&
                member.height > 0.0f && member.bevel >= 0.0f,
                label + ": member " + member.id + " has invalid cross-section");
        require(materials.count(member.material) != 0,
                label + ": member " + member.id + " has unknown material " + member.material);
        require(partIds.count(member.partId) != 0,
                label + ": member " + member.id + " part id '" + member.partId +
                "' has no descriptor");
        adjacency[static_cast<std::size_t>(member.nodeA)].push_back(member.nodeB);
        adjacency[static_cast<std::size_t>(member.nodeB)].push_back(member.nodeA);
    }

    // No member may pass through a node that is not one of its declared endpoints
    // ("no member extends beyond its node endpoints" / no beams through beams).
    for (const auto& member : spec.members) {
        const V3 axis = member.end - member.start;
        const float len = length(axis);
        const V3 dir = axis * (1.0f / len);
        for (int ni = 0; ni < static_cast<int>(spec.nodes.size()); ++ni) {
            if (ni == member.nodeA || ni == member.nodeB) continue;
            const V3 rel = spec.nodes[static_cast<std::size_t>(ni)].position - member.start;
            const float t = dot(rel, dir);
            if (t <= 0.01f * len || t >= 0.99f * len) continue;
            const float perp = length(rel - dir * t);
            require(perp > 0.02f,
                    label + ": member " + member.id + " passes through unrelated node " +
                    spec.nodes[static_cast<std::size_t>(ni)].id);
        }
    }

    // No duplicate collinear overlapping members (contiguous splits sharing a
    // single endpoint point with zero overlap are allowed).
    for (std::size_t i = 0; i < spec.members.size(); ++i) {
        const auto& a = spec.members[i];
        const V3 da = unit(a.end - a.start);
        const float lenA = length(a.end - a.start);
        for (std::size_t j = i + 1; j < spec.members.size(); ++j) {
            const auto& b = spec.members[j];
            const V3 db = unit(b.end - b.start);
            if (std::abs(dot(da, db)) < 0.9995f) continue;
            const auto lineDistance = [&](V3 p) {
                const V3 rel = p - a.start;
                return length(rel - da * dot(rel, da));
            };
            if (lineDistance(b.start) > 5e-4f || lineDistance(b.end) > 5e-4f) continue;
            const float t0 = dot(b.start - a.start, da);
            const float t1 = dot(b.end - a.start, da);
            const float overlap = std::min(lenA, std::max(t0, t1)) -
                                  std::max(0.0f, std::min(t0, t1));
            require(overlap <= 2e-4f,
                    label + ": duplicate collinear overlapping members " + a.id +
                    " and " + b.id);
        }
    }

    // Connectivity: every structural node/member is reachable from the main
    // frame root.
    std::vector<bool> visited(spec.nodes.size(), false);
    std::vector<int> stack{spec.rootNode};
    visited[static_cast<std::size_t>(spec.rootNode)] = true;
    while (!stack.empty()) {
        const int node = stack.back();
        stack.pop_back();
        for (int next : adjacency[static_cast<std::size_t>(node)]) {
            if (!visited[static_cast<std::size_t>(next)]) {
                visited[static_cast<std::size_t>(next)] = true;
                stack.push_back(next);
            }
        }
    }
    for (std::size_t ni = 0; ni < spec.nodes.size(); ++ni) {
        require(visited[ni], label + ": frame node disconnected from main frame: " +
                spec.nodes[ni].id);
        require(!adjacency[ni].empty(), label + ": frame node has no members: " +
                spec.nodes[ni].id);
    }

    // Clearance audit against approximate wheel/header/exhaust/intake/suspension
    // packaging zones derived from cfg/info.
    const std::array<VehicleFrameClearanceCategory, 5> categories{{
        VehicleFrameClearanceCategory::wheel,
        VehicleFrameClearanceCategory::header,
        VehicleFrameClearanceCategory::exhaust,
        VehicleFrameClearanceCategory::intake,
        VehicleFrameClearanceCategory::suspension,
    }};
    const std::array<const char*, 5> categoryNames{{
        "wheel", "header", "exhaust", "intake", "suspension",
    }};
    std::array<double, 5> minimums{};
    minimums.fill(std::numeric_limits<double>::infinity());
    std::array<std::string, 5> detail{};
    std::array<int, 5> zoneCounts{};
    for (const auto& zone : spec.clearanceZones) {
        const auto categoryIndex = static_cast<std::size_t>(zone.category);
        require(categoryIndex < categories.size(), label + ": invalid clearance category");
        ++zoneCounts[categoryIndex];
    }
    require(zoneCounts[0] == 4 && zoneCounts[1] >= 1 && zoneCounts[2] >= 2 &&
            zoneCounts[3] >= 1 && zoneCounts[4] >= 8,
            label + ": clearance zone categories are incomplete");
    for (const auto& member : spec.members) {
        for (const auto& zone : spec.clearanceZones) {
            const double distance = static_cast<double>(memberZoneClearance(member, zone));
            require(std::isfinite(distance), label + ": nonfinite frame clearance");
            const auto categoryIndex = static_cast<std::size_t>(zone.category);
            if (distance < minimums[categoryIndex]) {
                minimums[categoryIndex] = distance;
                detail[categoryIndex] = member.id + "/" + zone.id;
            }
        }
    }
    for (std::size_t ci = 0; ci < categories.size(); ++ci) {
        require(minimums[ci] > 0.0,
                label + ": frame member " + detail[ci] + " occupies " +
                categoryNames[ci] + " clearance zone (clearance " +
                std::to_string(minimums[ci]) + " m)");
    }
    if (printSummary) {
        std::cout << "[PASS] frame " << std::setw(17) << std::left << label << std::right
                  << " nodes=" << spec.nodes.size() << " members=" << spec.members.size()
                  << std::setprecision(2) << std::fixed
                  << " min_clearance_mm wheel=" << minimums[0] * 1000.0
                  << " header=" << minimums[1] * 1000.0
                  << " exhaust=" << minimums[2] * 1000.0
                  << " intake=" << minimums[3] * 1000.0
                  << " suspension=" << minimums[4] * 1000.0
                  << std::defaultfloat << std::setprecision(6)
                  << " (" << detail[0] << "; " << detail[1] << "; " << detail[2]
                  << "; " << detail[3] << "; " << detail[4] << ")\n";
    }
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
                checkFrameSpec(layoutPreset.vehicle, info, parts, materialIds, label,
                               layout == DriveLayout::allWheelDrive);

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
                if (layout == DriveLayout::allWheelDrive)
                    checkSteeringKinematics(layoutPreset.vehicle, info, label);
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
