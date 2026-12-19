#include "kinetra/vehicle_visual_model.hpp"
#include "kinetra/vehicle_visual_library.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace kinetra {
namespace {

using namespace kinetra::visual;

V3 engineMount(const VehicleConfig& cfg, const VisualEngineInfo& info) {
    float rearStation=0;
    for (int i=0;i<info.count;++i) rearStation=std::min(rearStation,static_cast<float>(info.station[i]));
    return {-static_cast<float>(cfg.cgToRear)+0.30f-rearStation,0,-0.08f};
}
V3 axleDifferential(int axle, const VehicleConfig& cfg) {
    return {static_cast<float>(axle==0?cfg.cgToFront:-cfg.cgToRear),0,-0.12f};
}
float pivotY(const VehicleConfig& cfg) { return static_cast<float>(cfg.trackWidth)*0.29f; }

} // namespace

std::vector<std::string> vehicleVisualMaterialIds() {
    std::vector<std::string> ids;
    for (const auto& entry : visual::vehicleVisualMaterialPalette())
        ids.emplace_back(entry.id);
    return ids;
}

VisualEngineInfo makeVisualEngineInfo(const EngineConfig& engine, DriveLayout layout, double finalDrive) {
    VisualEngineInfo info;
    info.valid = true;
    const auto layoutGeometry = geometry(engine);
    info.count = static_cast<int>(layoutGeometry.size());
    info.stroke = engine.stroke;
    info.rod = engine.rod;
    info.bankAngle = engine.bankAngle;
    info.bore = engine.bore;
    info.finalDrive = finalDrive;
    info.layout = layout;
    info.idleRpm = engine.idleRpm;
    info.limitRpm = engine.limitRpm;
    info.intakeBranches = engine.intakeBranches();
    info.intakePlenums = engine.intakePlenums();
    info.intakeDiameter = engine.intakeDiameter;
    info.exhaustDiameter = engine.exhaustDiameter;
    info.throttleDiameter = engine.throttleDiameter;
    info.airboxDiameter = engine.airboxDiameter;
    info.tailDiameter = engine.tailDiameter;
    info.mufflerLength = engine.mufflerLength;
    info.mufflerDiameter = engine.mufflerDiameter;
    info.collectorVolume = engine.collectorVolume;
    info.resonatorLength = engine.resonatorLength;
    info.resonatorDiameter = engine.resonatorDiameter;
    info.crossover = engine.crossover;
    info.crossoverDiameter = engine.crossoverDiameter;
    info.intake = engine.intake;
    info.exhaust = engine.exhaust;
    for (std::size_t i = 0; i < layoutGeometry.size() && i < info.station.size(); ++i) {
        info.station[i] = layoutGeometry[i].station;
        info.bankAngleCyl[i] = layoutGeometry[i].bankAngle;
        info.phase[i] = layoutGeometry[i].phase;
        info.cylinderBank[i] = layoutGeometry[i].bank;
    }
    return info;
}

std::vector<VisualPartDescriptor> vehicleVisualPartDescriptors(const VehicleConfig& cfg,
                                                                 const VisualEngineInfo& info) {
    std::vector<VisualPartDescriptor> parts;
    const auto add = [&](std::string id, std::string parent, std::string material,
                         std::array<float, 3> pivot, bool animated = false,
                         std::array<float, 3> axis = {0.0f, 0.0f, 0.0f}) {
        parts.push_back({std::move(id), std::move(parent), std::move(material), pivot, axis, animated});
    };
    const float f = static_cast<float>(cfg.cgToFront);
    const float r = -static_cast<float>(cfg.cgToRear);
    const float halfTrack = static_cast<float>(cfg.trackWidth * 0.5);
    const float wheelRadius = static_cast<float>(cfg.tire.radius);
    const V3 engineOrigin = engineMount(cfg, info);
    const V3 rearDiff = axleDifferential(1, cfg);
    const V3 frontDiff = axleDifferential(0, cfg);

    add("frame_main", "", "aluminium", {0.0f, 0.0f, 0.0f});
    add("frame_front_cradle", "frame_main", "aluminium", {f, 0.0f, -0.235f});
    add("frame_rear_cradle", "frame_main", "aluminium", {r, 0.0f, -0.235f});
    add("bulkhead", "frame_main", "aluminium",
        {std::max(r + 0.93f, engineOrigin.x + 0.37f), 0.0f, -0.10f});
    add("floor_pan", "frame_main", "aluminium", {(f + r) * 0.5f, 0.0f, -0.331f});
    add("steering_rack", "frame_front_cradle", "steel", {f + 0.12f, 0.0f, -0.16f}, true,
        {0.0f, 1.0f, 0.0f});
    add("engine_block", "frame_rear_cradle", "cast_aluminium",
        {engineOrigin.x, engineOrigin.y, engineOrigin.z});
    add("engine_crank", "engine_block", "steel",
        {engineOrigin.x, engineOrigin.y, engineOrigin.z}, true, {1.0f, 0.0f, 0.0f});
    add("engine_flywheel", "engine_crank", "steel", {engineOrigin.x - 0.05f, 0.0f, engineOrigin.z},
        true, {1.0f, 0.0f, 0.0f});
    add("transaxle_case", "frame_rear_cradle", "cast_aluminium",
        {rearDiff.x + 0.05f, 0.0f, rearDiff.z + 0.04f});
    add("front_differential", "frame_front_cradle", "cast_aluminium",
        {frontDiff.x, frontDiff.y, frontDiff.z}, true, {0.0f, 1.0f, 0.0f});
    add("rear_differential", "transaxle_case", "cast_aluminium",
        {rearDiff.x, rearDiff.y, rearDiff.z}, true, {0.0f, 1.0f, 0.0f});
    if (info.layout != DriveLayout::rearWheelDrive)
        add("propshaft", "transaxle_case", "steel",
            {(rearDiff.x + frontDiff.x) * 0.5f, 0.0f, -0.18f}, true, {1.0f, 0.0f, 0.0f});

    const std::array<const char*, 4> corner{"fl", "fr", "rl", "rr"};
    const std::array<float, 4> axleX{f, f, r, r};
    const std::array<float, 4> sideY{halfTrack, -halfTrack, halfTrack, -halfTrack};
    for (int i = 0; i < 4; ++i) {
        const std::string c = corner[static_cast<std::size_t>(i)];
        const std::array<float, 3> wheelPivot{axleX[static_cast<std::size_t>(i)],
                                                sideY[static_cast<std::size_t>(i)], wheelRadius};
        const bool driven = info.layout == DriveLayout::allWheelDrive
            || (info.layout == DriveLayout::frontWheelDrive && i < 2)
            || (info.layout == DriveLayout::rearWheelDrive && i >= 2);
        add("upright_" + c, "frame_" + std::string(i < 2 ? "front" : "rear") + "_cradle",
            "cast_aluminium", wheelPivot, false);
        add("wheel_" + c, "upright_" + c, "aluminium", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("tire_" + c, "wheel_" + c, "rubber", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("rotor_" + c, "upright_" + c, "steel", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("caliper_" + c, "upright_" + c, "ceramic_brake",
            {axleX[static_cast<std::size_t>(i)], sideY[static_cast<std::size_t>(i)], wheelRadius * 0.45f});
        add("wishbone_upper_" + c, "frame_main", "steel", wheelPivot, true);
        add("wishbone_lower_" + c, "frame_main", "steel", wheelPivot, true);
        add("coilover_" + c, "frame_main", "aluminium",
            {axleX[static_cast<std::size_t>(i)], sideY[static_cast<std::size_t>(i)] * 0.58f, 0.115f}, true);
        add("steering_link_" + c, "steering_rack", "steel", wheelPivot, true);
        if (driven)
            add("halfshaft_" + c, i < 2 ? "front_differential" : "rear_differential", "steel",
                wheelPivot, true, {0.0f, 1.0f, 0.0f});
    }

    for (int i = 0; i < info.count && i < 16; ++i) {
        const float station = engineOrigin.x + static_cast<float>(info.station[i]);
        const std::string suffix = std::to_string(i);
        add("engine_piston_" + suffix, "engine_block", "aluminium",
            {station, engineOrigin.y, engineOrigin.z + 0.10f}, true);
        add("engine_rod_" + suffix, "engine_crank", "steel",
            {station, engineOrigin.y, engineOrigin.z + 0.05f}, true);
        add("engine_cam_intake_" + suffix, "engine_block", "bronze",
            {station, engineOrigin.y, engineOrigin.z + 0.18f}, true, {1.0f, 0.0f, 0.0f});
        add("engine_cam_exhaust_" + suffix, "engine_block", "bronze",
            {station, engineOrigin.y, engineOrigin.z + 0.18f}, true, {1.0f, 0.0f, 0.0f});
        add("engine_valve_intake_" + suffix, "engine_block", "steel",
            {station, engineOrigin.y, engineOrigin.z + 0.16f}, true);
        add("engine_valve_exhaust_" + suffix, "engine_block", "bronze",
            {station, engineOrigin.y, engineOrigin.z + 0.16f}, true);
        add("intake_runner_" + suffix, "engine_block", "cast_aluminium",
            {station, engineOrigin.y, engineOrigin.z + 0.18f});
        add("exhaust_header_" + suffix, "engine_block", "stainless_exhaust",
            {station, engineOrigin.y, engineOrigin.z + 0.05f});
    }
    const int tailBankCount = info.count > 0
        ? std::min(2, (info.intakeBranches == 1 && info.count == 4) ? 1 : 2) : 0;
    for (int bank = 0; bank < tailBankCount; ++bank) {
        const std::string suffix = std::to_string(bank);
        const float sign = bank == 0 ? -1.0f : 1.0f;
        add("exhaust_collector_" + suffix, "engine_block", "stainless_exhaust",
            {engineOrigin.x - 0.38f, sign * 0.16f, -0.20f});
        add("exhaust_muffler_" + suffix, "exhaust_collector_" + suffix, "stainless_exhaust",
            {r - 0.62f, sign * 0.27f, -0.19f});
        add("exhaust_tailpipe_" + suffix, "exhaust_muffler_" + suffix, "stainless_exhaust",
            {r - 0.95f, sign * 0.27f, -0.19f});
    }
    return parts;
}

void buildVehicleVisualStatic(const VehicleConfig& cfg, const VisualEngineInfo& info,
                              VehicleVisualStaticMeshes& meshes, VehicleVisualMetrics& metrics) {
    buildVehicleVisualStatic(cfg, info, meshes, metrics, VehicleVisualLod::full);
}

void buildVehicleVisualStatic(const VehicleConfig& cfg, const VisualEngineInfo& info,
                              VehicleVisualStaticMeshes& meshes, VehicleVisualMetrics& metrics,
                              VehicleVisualLod lodLevel) {
    const auto& lod = vehicleVisualLodSettings(lodLevel);
    const auto palette = [](std::string_view id) { return vehicleVisualMaterialColor(id); };
    Builder& carOpaque = meshes.opaque;
    Builder& carTransparent = meshes.transparent;
    Builder& wheel = meshes.wheel;
    Builder& tireMesh = meshes.tire;
    Builder& caliper = meshes.caliper;
        (void)carTransparent;
        const float radius = static_cast<float>(cfg.tire.radius);
        const float width = 0.27f;
        const V3 engineOrigin=engineMount(cfg, info);
        // A connected space frame uses the same nodes for each extrusion and its
        // adjoining members. All coordinates are in chassis-local metres.
        {
            const float f=static_cast<float>(cfg.cgToFront), r=-static_cast<float>(cfg.cgToRear);
            const float p=pivotY(cfg), sill=static_cast<float>(cfg.trackWidth)*0.39f;
            const Color alloy=palette("aluminium");
            const Color cast=palette("cast_aluminium");
            const Color floor=palette("cast_iron");
            const Color bolt=palette("steel");
            const Color machined=palette("aluminium");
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
                    // Gusset plate tying the tower pickup apex to both upper
                    // cradle arms, plus a bolted tower flange cap.
                    addGusset(carOpaque,top+V3{0,0,-0.018f},upperIn-top,upperOut-top,0.010f,alloy);
                    addFlange(carOpaque,top+V3{0,0,0.018f},V3{0,0,1},0.024f,0.068f,0.008f,
                              cast,5,0.0065f,bolt,bolt,lod,20,false);
                    for(V3 pickup:{lowerIn,lowerOut,upperIn,upperOut}) {
                        // Clevis ears straddle the inboard suspension pivot.
                        for(float dx:{-0.026f,0.026f}) {
                            V3 ear=pickup+V3{dx,0,0};
                            carOpaque.box(ear+V3{0,sign*0.019f,0},{0.006f,0.026f,0.028f},cast);
                        }
                        carOpaque.cylinder(pickup-V3{0.036f,0,0},pickup+V3{0.036f,0,0},0.010f,0.010f,12,bolt);
                        addBolt(carOpaque,pickup+V3{0.036f,0,0},V3{1,0,0},0.0135f,0.010f,bolt,lod,bolt);
                        addBolt(carOpaque,pickup-V3{0.036f,0,0},V3{-1,0,0},0.0135f,0.010f,bolt,lod,bolt);
                    }
                    // Small bolted flange pads at the cradle/bulkhead nodes.
                    for(V3 node:{lowerIn,lowerOut}) {
                        addBolt(carOpaque,node+V3{0,sign*0.032f,0},V3{0,sign,0},0.009f,0.008f,
                                bolt,lod,bolt);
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
            // Bolted flange pads at the cross-member/side-node junctions.
            const std::array<V3, 9> jointNodes{{
                {toe,sill,sillZ},{firewall,sill,sillZ},{toe-0.23f,sill,0.28f},
                {firewall-0.04f,sill,0.34f},{(firewall+toe)*0.5f,sill,sillZ},
                {f+0.20f,p,cradleZ},{f-0.20f,p,cradleZ},
                {r+0.20f,p,cradleZ},{r-0.20f,p,cradleZ}}};
            for(V3 node:jointNodes) {
                for(float sign:{-1.f,1.f})
                    addBolt(carOpaque,{node.x,sign*node.y,node.z},{0,sign,0},
                            0.010f,0.009f,bolt,lod,bolt);
            }
            // The documented three front heat exchangers fill the otherwise open crash bay.
            // Their coolant circuit is a packaging model; the engine's wall heat model is independent.
            const Color core=palette("cast_iron");
            const Color fin=palette("cast_aluminium");
            const Color hose=palette("rubber");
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
                // Hose clamps collar the radiator outlets and junction manifold.
                addPipeClamp(carOpaque,sidePort-V3{0.020f,0,0},V3{1,0,0},0.021f,0.011f,
                             bolt,bolt,lod,true,16);
                addPipeClamp(carOpaque,centrePort-V3{0.020f,0,0},V3{1,0,0},0.021f,0.011f,
                             bolt,bolt,lod,true,16);
                const V3 junction{f+0.18f,sign*0.31f,-0.18f};
                const int hoseSides=lod.scaledSegments(16,8);
                carOpaque.smoothTube({sidePort,{f+0.28f,sign*0.30f,-0.15f},junction},0.016f,hose,hoseSides);
                carOpaque.smoothTube({centrePort,{f+0.34f,sign*0.18f,-0.19f},junction},0.014f,hose,hoseSides);
                carOpaque.cylinder(junction+V3{0.035f,0,0},junction-V3{0.035f,0,0},0.022f,0.022f,16,cast);
                addWeldCollar(carOpaque,junction+V3{0.018f,0,0},V3{1,0,0},0.022f,0.010f,
                              machined,lod,16);
                carOpaque.smoothTube({junction,{f-0.10f,sign*0.35f,-0.19f},
                    {toe,sign*0.35f,-0.20f},{firewall,sign*0.35f,-0.20f},
                    {engineOrigin.x+forwardStation+0.12f,sign*0.16f,engineOrigin.z-0.015f}},0.018f,hose,hoseSides);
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
            const Color cast=palette("cast_aluminium");
            const Color machined=palette("aluminium");
            const Color gasket=palette("carbon_fibre");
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
                    addBolt(carOpaque,edge+axis*(deck+0.030f),axis,0.011f,0.009f,machined,lod,machined);
                }
                carOpaque.cylinder(base+axis*(deck-0.045f),base+axis*(deck-0.004f),bore*0.53f,bore*0.53f,28,machined,false);
            }
            // Fastener rows along the crankcase lower rails and cast stiffening
            // ribs across the open lower web.
            {
                const float railZ=engineOrigin.z-0.073f;
                const float railSpacing=(x1-x0)/std::max(2,info.count);
                for(int i=0;i<info.count;++i) {
                    const float x=x0+railSpacing*(static_cast<float>(i)+0.5f);
                    for(float sign:{-1.f,1.f})
                        addBolt(carOpaque,{x,sign*0.070f,railZ},V3{0,sign,0},0.0075f,0.007f,
                                machined,lod,machined);
                }
                addCastRibs(carOpaque,{engineOrigin.x,0,railZ-0.028f},V3{0,0,-1},V3{1,0,0},
                            x1-x0-0.02f,0.105f,4,0.007f,0.008f,cast,lod);
            }
            const Color intakeMetal = palette("aluminium");
            const Color exhaustMetal = palette("stainless_exhaust");
            const Color exhaustHeat = palette("heat_wrap");
            const Color chrome = palette("chrome");
            const Color dark = palette("carbon_fibre");
            const Color steel = palette("steel");
            const bool opposed=std::abs(info.bankAngle)>150.0;
            const float plenumZ=engineOrigin.z+(opposed?0.23f:deck+0.12f);
            const float lengthX=std::max(0.24f,inlineLength);
            for(int plenum=0;plenum<info.intakePlenums;++plenum) {
                const float y=info.intakePlenums==1?0.f:(plenum==0?-0.051f:0.051f);
                const float width=info.intakePlenums==1?0.18f:0.086f;
                carOpaque.beam({engineOrigin.x-lengthX*0.5f,y,plenumZ},
                               {engineOrigin.x+lengthX*0.5f,y,plenumZ},width,0.070f,0.016f,dark);
                addCastRibs(carOpaque,{engineOrigin.x,y,plenumZ+0.035f},V3{0,0,1},V3{1,0,0},
                            lengthX*0.72f,width*0.55f,3,0.010f,0.006f,intakeMetal,lod);
            }
            const float intakeRadius=static_cast<float>(info.intakeDiameter*0.5+0.0015);
            const float headerRadius=static_cast<float>(info.exhaustDiameter*0.5+0.0015);
            const int headerSides=lod.scaledSegments(24,10);
            const int tailSides=lod.scaledSegments(24,10);
            const float throatRadius=static_cast<float>(info.throttleDiameter*0.5+0.0025);
            const float airboxRadius=static_cast<float>(info.airboxDiameter*0.5+0.0015);
            // Front crankshaft pulley with belt grooves and a central fastener.
            {
                const float pulleyX=engineOrigin.x+maxStation+0.088f;
                const float pulleyRadius=std::max(0.048f,bore*0.72f);
                addGroovedPulley(carOpaque,{pulleyX,0,engineOrigin.z},V3{1,0,0},
                                 pulleyRadius,0.032f,3,machined,lod,24);
                addBolt(carOpaque,{pulleyX+0.014f,0,engineOrigin.z},V3{1,0,0},
                        0.013f,0.010f,steel,lod,machined);
            }
            for(int branch=0;branch<info.intakeBranches;++branch) {
                const float sign=info.intakeBranches==1?1.f:(branch==0?-1.f:1.f);
                const V3 throttle{engineOrigin.x+lengthX*0.5f,info.intakeBranches==1?0.f:sign*0.055f,plenumZ};
                carOpaque.cylinder(throttle,throttle+V3{0.055f,0,0},throatRadius,throatRadius,24,intakeMetal,false);
                const V3 boxPort{engineOrigin.x+lengthX*0.5f+0.14f,sign*0.26f,plenumZ-0.07f};
                carOpaque.smoothTube({throttle+V3{0.055f,0,0},throttle+V3{0.12f,sign*0.045f,0.015f},boxPort},airboxRadius,dark);
                carOpaque.beam(boxPort,boxPort+V3{0,sign*0.18f,0},0.19f,0.10f,0.020f,dark);
                carOpaque.beam(boxPort+V3{0,sign*0.13f,-0.05f},
                    {boxPort.x,sign*pivotY(cfg),-0.23f},0.025f,0.025f,0.005f,intakeMetal);
            }
            // Intake and exhaust ports derive their direction from the local
            // head plane. On a boxer the exhaust exits downwards, on a V engine
            // it exits out and down, and on an inline engine it exits sideways.
            struct PrimaryPort { V3 position, direction; };
            std::array<std::vector<PrimaryPort>,2> exhaustPorts;
            metrics.headerClearance=std::numeric_limits<double>::infinity();
            metrics.headerBendRadius=std::numeric_limits<double>::infinity();
            metrics.visualCollectorCount=metrics.visualPrimaryCount=0;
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
                addPipeClamp(carOpaque,intake-outward*0.003f,outward,intakeRadius+0.006f,
                             0.010f,steel,steel,lod,true,20);
                const int intakeSides=lod.scaledSegments(20,8);
                carOpaque.smoothTube({intake,intake-outward*0.045f,intakeEnd},
                                     intakeRadius,intakeMetal,intakeSides);
                const V3 port=head+outward*(bore*0.68f);
                carOpaque.cylinder(port-outward*0.009f,port+outward*0.012f,
                                   headerRadius+0.010f,headerRadius+0.010f,24,exhaustMetal);
                for(float dx:{-1.f,1.f}) {
                    const V3 bolt=port+V3{dx*(headerRadius+0.014f),0,0}-outward*0.005f;
                    addBolt(carOpaque,bolt,outward,0.007f,0.018f,machined,lod,machined);
                }
                addWeldCollar(carOpaque,port+outward*0.022f,outward,headerRadius,
                              0.012f,exhaustMetal,lod,20);
                exhaustPorts[bank].push_back({port,outward});
            }
            const float rear=-static_cast<float>(cfg.cgToRear);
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
                ++metrics.visualCollectorCount;
                metrics.visualPrimaryCount+=static_cast<int>(ports.size());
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
                            metrics.headerBendRadius=std::min(metrics.headerBendRadius,speed*speed*speed/k);
                        }
                    }
                    const V3 finish{inletX-0.004f,laneY,laneZ};
                    const int straightSamples=std::max(1,static_cast<int>(std::ceil(length(finish-d)/0.003f)));
                    for(int i=1;i<=straightSamples;++i)
                        curve.push_back(d+(finish-d)*(static_cast<float>(i)/straightSamples));
                    carOpaque.sweepTube(curve,headerRadius,exhaustMetal,headerSides);
                    for(const auto& other:routes)
                        for(std::size_t k=1;k<curve.size();++k)
                            for(std::size_t m=1;m<other.size();++m)
                                metrics.headerClearance=std::min(metrics.headerClearance,static_cast<double>(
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
                carOpaque.smoothTube({collectorOut,p1,p2,p3},tailRadius,exhaustMetal,tailSides);
                addWeldCollar(carOpaque,collectorOut-V3{0.010f,0,0},V3{1,0,0},tailRadius,
                              0.014f,exhaustMetal,lod,20);
                addPipeClamp(carOpaque,p2,unit(p3-p1),tailRadius,0.014f,steel,steel,
                             lod,true,20);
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
                        addBolt(carOpaque,{x,sign*(0.27f+mufflerRadius+0.004f),-0.19f},
                                {0,sign,0},0.008f,0.007f,steel,lod,steel);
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
            if(!std::isfinite(metrics.headerClearance)) metrics.headerClearance=0;
            if(!std::isfinite(metrics.headerBendRadius)) metrics.headerBendRadius=0;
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
            const Color cast=palette("cast_aluminium");
            const Color steel=palette("steel");
            const Color machined=palette("aluminium");
            const Color iron=palette("cast_iron");
            const V3 rear=axleDifferential(1, cfg), front=axleDifferential(0, cfg);
            const V3 bell=rear+V3{0.20f,0,0.04f};
            carOpaque.cylinder(bell+V3{0.060f,0,0},bell-V3{0.09f,0,0},0.142f,0.105f,36,cast,false);
            carOpaque.cylinder(bell+V3{0.060f,0,0},bell+V3{0.045f,0,0},0.148f,0.148f,36,steel,false);
            carOpaque.beam(rear+V3{-0.25f,0,0.035f},rear+V3{0.12f,0,0.035f},0.25f,0.23f,0.035f,cast);
            carOpaque.beam(rear+V3{-0.37f,0,0.035f},rear+V3{-0.25f,0,0.035f},0.20f,0.18f,0.033f,cast);
            carOpaque.beam(rear+V3{-0.257f,0,0.035f},rear+V3{-0.243f,0,0.035f},0.257f,0.237f,0.035f,steel);
            addCastRibs(carOpaque,{rear.x-0.078f,0,rear.z+0.147f},V3{0,0,1},V3{0,1,0},
                        0.194f,0.284f,5,0.013f,0.016f,cast,lod);
            const int sideRibCount=lod.scaledCount(5,2);
            for(int k=0;k<sideRibCount;++k) {
                const float x=rear.x-0.22f+0.071f*static_cast<float>(k);
                for(float sign:{-1.f,1.f})
                    carOpaque.beam({x,sign*0.103f,rear.z+0.147f},{x,sign*0.130f,rear.z+0.043f},
                                   0.012f,0.015f,0.003f,cast);
            }
            addBoltCircle(carOpaque,bell+V3{0.062f,0,0},V3{1,0,0},0.133f,8,0.008f,0.009f,
                          steel,machined,lod);
            // Axial cooling ribs on the differential/transaxle casings.
            addCastRibs(carOpaque,{rear.x-0.31f,0,rear.z+0.126f},V3{0,0,1},V3{1,0,0},
                        0.11f,0.16f,3,0.010f,0.012f,cast,lod);
            addCastRibs(carOpaque,{rear.x-0.31f,0,rear.z},V3{0,-1,0},V3{1,0,0},
                        0.11f,0.14f,3,0.010f,0.011f,cast,lod);
            for(int axle=0;axle<2;++axle) {
                if((axle==0&&info.layout==DriveLayout::rearWheelDrive)||
                   (axle==1&&info.layout==DriveLayout::frontWheelDrive)) continue;
                const V3 diff=axle==0?front:rear;
                carOpaque.cylinder(diff-V3{0,0.12f,0},diff+V3{0,0.12f,0},0.092f,0.092f,20,cast);
                for(float sign:{-1.f,1.f}) {
                    carOpaque.cylinder(diff+V3{0,sign*0.10f,0},diff+V3{0,sign*0.16f,0},0.055f,0.040f,16,steel);
                    addFlange(carOpaque,diff+V3{0,sign*0.105f,0},{0,sign,0},0.020f,0.060f,
                              0.012f,cast,4,0.006f,steel,machined,lod,16,true);
                }
            }
            carOpaque.beam(front-V3{0.15f,0,0},front+V3{0.11f,0,0},0.13f,0.15f,0.025f,cast);
            addCastRibs(carOpaque,{front.x-0.02f,0,front.z+0.095f},V3{0,0,1},V3{1,0,0},
                        0.21f,0.085f,3,0.010f,0.011f,cast,lod);
            carOpaque.cylinder(front+V3{0.12f,-0.34f,-0.04f},front+V3{0.12f,0.34f,-0.04f},0.026f,0.026f,16,steel);
            carOpaque.cylinder(rear+V3{-0.11f,-0.34f,-0.04f},rear+V3{-0.11f,0.34f,-0.04f},0.018f,0.018f,14,cast);
            const V3 a=rear+V3{0.08f,0.16f,-0.08f}, b{rear.x+0.88f,0.16f,-0.20f},
                     c{rear.x+1.12f,0,-0.20f}, d=front+V3{-0.10f,0,-0.04f};
            if(info.layout!=DriveLayout::rearWheelDrive) {
                for(auto pair:{std::pair{a,b},std::pair{b,c},std::pair{c,d}})
                    carOpaque.cylinder(pair.first,pair.second,0.025f,0.025f,16,steel);
                for(V3 joint:{a,b,c,d}) carOpaque.sphere(joint,0.036f,cast,12,7);
                // Bolted propshaft flange joints at the gearbox and front final drive.
                addFlange(carOpaque,a,unit(b-a),0.022f,0.052f,0.012f,iron,4,0.007f,steel,machined,lod,16,true);
                addFlange(carOpaque,d,unit(d-c),0.020f,0.050f,0.012f,iron,4,0.007f,steel,machined,lod,16,true);
            }
        }
        // --- Cached wheel and brake-caliper local meshes (axis = local Y) ---
        {
            const Color tire = palette("rubber");
            const Color rim = palette("aluminium");
            const Color rimDark = palette("cast_iron");
            const Color disc = palette("steel");
            const Color caliperColor = palette("ceramic_brake");
            const Color hubNut = palette("chrome");
            const Color boltColor = palette("steel");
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
                    addBolt(wheel, lugCenter, V3{0, faceSign, 0}, 0.0105f, 0.012f,
                            hubNut, lod, boltColor);
                }
                addBolt(wheel, {0, faceSign * width * 0.50f, 0}, V3{0, faceSign, 0},
                        0.030f, 0.014f, hubNut, lod, boltColor);
                // Rotor retaining screws on the outer disc face.
                const int rotorBolts = lod.smallFasteners ? lod.scaledCount(5, 3) : 0;
                for (int s = 0; s < rotorBolts; ++s) {
                    const float a = 6.2831853f * static_cast<float>(s) / static_cast<float>(rotorBolts);
                    const V3 radial{std::cos(a) * radius * 0.34f, 0, std::sin(a) * radius * 0.34f};
                    addBolt(wheel, radial + V3{0, faceSign * 0.016f, 0}, V3{0, faceSign, 0},
                            0.0045f, 0.004f, boltColor, lod, {}, false);
                }
            }
            addVentedRotor(wheel,{0,0,0},V3{0,1,0},radius*0.22f,radius*0.55f,
                           0.016f,0.008f,20,disc,lod,64);
            wheel.cylinder({0,-0.024f,0},{0,0.024f,0},radius*0.24f,radius*0.24f,
                           lod.scaledSegments(32,16),rimDark);
            caliper.beam({-radius*0.29f,0,radius*0.45f},{radius*0.08f,0,radius*0.45f},0.088f,0.062f,0.012f,caliperColor);
            for(float sign:{-1.f,1.f}) {
                caliper.beam({-radius*0.29f,sign*0.045f,radius*0.40f},{radius*0.08f,sign*0.045f,radius*0.40f},
                             0.030f,0.078f,0.008f,caliperColor);
                for(float x:{-radius*0.22f,-radius*0.04f})
                    caliper.cylinder({x,sign*0.045f,radius*0.40f},{x,sign*0.064f,radius*0.40f},0.025f,0.022f,12,caliperColor);
                for(float x:{-radius*0.26f,radius*0.055f})
                    addBolt(caliper,{x,sign*0.060f,radius*0.40f},{0,sign,0},0.0085f,0.008f,
                            boltColor,lod,boltColor);
            }
        }
}

void buildVehicleVisualDynamic(const VehicleConfig& cfg, const VehicleState& vehicle,
                               const EngineState& engine, const Track::Surface& surface,
                               const VisualEngineInfo& info,
                               const std::array<double, 4>& visualWheelAngle,
                               Builder& carOpaque, Builder& carTransparent,
                               VehicleVisualMetrics& metrics) {
    buildVehicleVisualDynamic(cfg, vehicle, engine, surface, info, visualWheelAngle,
                              carOpaque, carTransparent, metrics, VehicleVisualLod::full);
}

void buildVehicleVisualDynamic(const VehicleConfig& cfg, const VehicleState& vehicle,
                               const EngineState& engine, const Track::Surface& surface,
                               const VisualEngineInfo& info,
                               const std::array<double, 4>& visualWheelAngle,
                               Builder& carOpaque, Builder& carTransparent,
                               VehicleVisualMetrics& metrics,
                               VehicleVisualLod lodLevel) {
    const auto& lod = vehicleVisualLodSettings(lodLevel);
    const auto palette = [](std::string_view id) { return vehicleVisualMaterialColor(id); };
    const double engineAngle = engine.angle;
    const double camIntake = engine.intakeCamOffset;
    const double camExhaust = engine.exhaustCamOffset;
    const V3 engineOrigin = engineMount(cfg, info);
        const Quat inverse = vehicle.orientation.conjugate();
        const Vec3 carPos{vehicle.x, vehicle.y, vehicle.z};
        std::array<Vec3, 4> wheelCenterWorld{};
        metrics.wheelCenterError=metrics.wheelSteerError=metrics.wheelCamberError=0;
        for (int i = 0; i < 4; ++i) {
            const auto index = static_cast<std::size_t>(i);
            const double lx = i < 2 ? cfg.cgToFront : -cfg.cgToRear;
            const double ly = (i == frontLeft || i == rearLeft) ? 0.5 * cfg.trackWidth : -0.5 * cfg.trackWidth;
            const Vec3 corner{lx, ly, 0.0};
            const Vec3 mountWorld = carPos + vehicle.orientation.rotate(corner);
            wheelCenterWorld[index] = {mountWorld.x, mountWorld.y, vehicle.wheelHeight[index]};
            const V3 center = toV3(wheelCenterWorld[index]);
            const Vec3 surfaceNormal=normalized(Vec3{surface.normalX,surface.normalY,surface.normalZ});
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
            metrics.uprightTransforms[index]=upright;
            const V3 measured=transformPoint(upright,{0,0,0});
            metrics.wheelCenterError=std::max(metrics.wheelCenterError,length(Vec3{measured.x,measured.y,measured.z}-wheelCenterWorld[index]));
            const V3 actualHeading=transformVector(upright,{1,0,0}), actualUp=transformVector(upright,{0,0,1});
            const double realizedSteer=std::atan2(dot(actualHeading,toV3(cross(surfaceNormal,tangent))),dot(actualHeading,toV3(tangent)));
            const double realizedCamber=std::asin(std::clamp(static_cast<double>(dot(actualUp,toV3(lateral))),-1.0,1.0));
            metrics.wheelSteerError=std::max(metrics.wheelSteerError,std::abs(realizedSteer-vehicle.wheelSteerAngle[index]));
            metrics.wheelCamberError=std::max(metrics.wheelCamberError,std::abs(realizedCamber-camber));
            const float tireWidth=i<2?0.235f:0.295f;
            const M4 spin=upright*M4::rotY(static_cast<float>(visualWheelAngle[index]))*M4::scale({1,tireWidth/0.27f,1});
            metrics.wheelTransforms[index]=spin;
            const V3 n=toV3(surfaceNormal);
            metrics.contactNormal[index]={dot(transformVector(spin,{1,0,0}),n),
                dot(transformVector(spin,{0,1,0}),n),dot(transformVector(spin,{0,0,1}),n)};
            metrics.contactOffset[index]=dot(n,center-V3{static_cast<float>(vehicle.x),static_cast<float>(vehicle.y),
                                    static_cast<float>(surface.height)});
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
            const Color alloy = palette("aluminium");
            const Color steel = palette("steel");
            const Color dark = palette("carbon_fibre");
            const Color bronze = palette("bronze");
            const Color pistonColor = palette("aluminium");
            const Color shaftMetal = palette("steel");
            const Color cvBoot = palette("rubber");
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
            const V3 rearDiff=axleDifferential(1, cfg), frontDiff=axleDifferential(0, cfg);
            const V3 fly{crankX0-0.02f,0,engineOrigin.z};
            carOpaque.cylinder(fly-V3{0.022f,0,0},fly+V3{0.018f,0,0},0.108f,0.108f,24,steel);
            carOpaque.cylinder(fly-V3{0.026f,0,0},fly-V3{0.021f,0,0},0.078f,0.078f,20,bronze);
            addBoltCircle(carOpaque,fly+V3{0.018f,0,0},V3{1,0,0},0.086f,8,0.006f,0.007f,
                          steel,alloy,lod);
            addRing(carOpaque,fly+V3{0.020f,0,0},V3{1,0,0},0.094f,0.111f,0.008f,
                    lod.scaledSegments(24,12),steel);
            carOpaque.box(fly,{0.030f,0.082f,0.008f},dark,crankRot);
            const float angle=static_cast<float>((visualWheelAngle[0]+visualWheelAngle[1])*0.5*info.finalDrive);
            const V3 mark{0,0.0255f*std::cos(angle),0.0255f*std::sin(angle)};
            if(info.layout!=DriveLayout::rearWheelDrive)
                carOpaque.cylinder({rearDiff.x+1.15f,mark.y,-0.20f+mark.z},
                                   {frontDiff.x-0.15f,mark.y,-0.16f+mark.z},0.0024f,0.0024f,6,bronze,false);
            const auto uprightPoint=[&](std::size_t i,V3 p) {
                const V3 world=transformPoint(metrics.uprightTransforms[i],p);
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
                const float theta=static_cast<float>(visualWheelAngle[index]);
                const V3 mark=(radial*std::cos(theta)+crossRadial*std::sin(theta))*0.023f;
                carOpaque.cylinder(inner+axis*0.10f+mark,hub-axis*0.10f+mark,0.0025f,0.0025f,5,bronze,false);
            }
        }
        // --- Moving suspension arms, springs, dampers and steering links ---
        {
            const Color armColor = palette("steel");
            const Color springColor = material(0.92f, 0.52f, 0.03f, 0.24f, 0.35f, 1.0f, 0.75f);
            const Color damperColor = palette("aluminium");
            const Color jointColor = palette("bronze");
            const Color boltColor = palette("steel");
            for (int i = 0; i < 4; ++i) {
                const auto index = static_cast<std::size_t>(i);
                const double side = (i == frontLeft || i == rearLeft) ? 1.0 : -1.0;
                const float sign=static_cast<float>(side);
                const float axle=static_cast<float>(i<2?cfg.cgToFront:-cfg.cgToRear);
                const auto uprightPoint=[&](V3 p) {
                    const V3 world=transformPoint(metrics.uprightTransforms[index],p);
                    return toV3(inverse.rotate(Vec3{world.x,world.y,world.z}-carPos));
                };
                const float inboard=i<2?0.100f:0.125f;
                const V3 lowerOuter=uprightPoint({0,-sign*inboard,-0.105f});
                const V3 upperOuter=uprightPoint({0,-sign*inboard,0.105f});
                const float innerY=sign*pivotY(cfg);
                const V3 lowerFront{axle+0.20f,innerY,-0.235f}, lowerRear{axle-0.20f,innerY,-0.235f};
                const V3 upperFront{axle+0.16f,innerY,-0.04f}, upperRear{axle-0.16f,innerY,-0.04f};
                carOpaque.beam(lowerFront,lowerOuter,0.045f,0.027f,0.007f,armColor);
                carOpaque.beam(lowerRear,lowerOuter,0.045f,0.027f,0.007f,armColor);
                carOpaque.beam(upperFront,upperOuter,0.034f,0.024f,0.006f,armColor);
                carOpaque.beam(upperRear,upperOuter,0.034f,0.024f,0.006f,armColor);
                for(V3 joint:{lowerFront,lowerRear,upperFront,upperRear}) {
                    carOpaque.cylinder(joint-V3{0.025f,0,0},joint+V3{0.025f,0,0},0.022f,0.022f,10,jointColor);
                    addBolt(carOpaque,joint+V3{0.025f,0,0},V3{1,0,0},0.013f,0.009f,
                            boltColor,lod,jointColor);
                    addBolt(carOpaque,joint-V3{0.025f,0,0},V3{-1,0,0},0.013f,0.009f,
                            boltColor,lod,jointColor);
                }
                carOpaque.beam(lowerOuter,upperOuter,0.044f,0.046f,0.010f,damperColor);
                carOpaque.sphere(lowerOuter,0.026f,jointColor,10,5);
                carOpaque.sphere(upperOuter,0.026f,jointColor,10,5);
                const V3 lowerMount=lowerOuter*0.76f+(lowerFront+lowerRear)*0.12f;
                const V3 topMount{axle,innerY,0.115f};
                const V3 damper=topMount-lowerMount;
                const V3 bottomSeat=lowerMount+damper*0.14f, topSeat=topMount-damper*0.10f;
                const V3 damperDir=unit(damper);
                carOpaque.cylinder(lowerMount,lowerMount+damper*0.58f,0.027f,0.027f,12,damperColor);
                carOpaque.cylinder(lowerMount+damper*0.50f,topMount,0.012f,0.012f,10,jointColor);
                carOpaque.cylinder(bottomSeat,bottomSeat+damper*0.035f,0.052f,0.052f,16,damperColor);
                carOpaque.cylinder(topSeat-damper*0.035f,topSeat,0.052f,0.052f,16,damperColor);
                addRing(carOpaque,bottomSeat+damper*0.040f,damperDir,0.016f,0.058f,0.007f,
                        lod.scaledSegments(18,10),damperColor);
                addRing(carOpaque,topSeat-damper*0.040f,damperDir,0.010f,0.058f,0.007f,
                        lod.scaledSegments(18,10),damperColor);
                addWeldCollar(carOpaque,lowerMount+damper*0.30f,damperDir,0.027f,0.016f,
                              boltColor,lod,16);
                carOpaque.helix(bottomSeat,topSeat,0.044f,6.0f,springColor,0.0075f,
                                lod.scaledSegments(40,18));
                const V3 rack{axle+(i<2?0.12f:-0.11f),sign*0.34f,-0.16f};
                const V3 tie=uprightPoint({i<2?0.075f:-0.075f,-sign*inboard,-0.025f});
                carOpaque.cylinder(rack,tie,0.012f,0.012f,10,armColor);
                carOpaque.sphere(tie,0.019f,jointColor,9,5);
            }
        }
        (void)carTransparent;
}

} // namespace kinetra
