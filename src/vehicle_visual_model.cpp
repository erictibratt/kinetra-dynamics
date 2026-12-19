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

constexpr float kStrutBraceZ = 0.165f;
constexpr float kAntiRollBarZ = -0.10f;
constexpr float kAntiRollBarHalfWidth = 0.58f;
constexpr float kAntiRollBushingY = 0.28f;
float antiRollBarX(const VehicleConfig& cfg, int axle) {
    const float axleX = static_cast<float>(axle == 0 ? cfg.cgToFront : -cfg.cgToRear);
    return axleX - 0.20f;
}
V3 brakeBodyAnchor(const VehicleConfig& cfg, int cornerIndex) {
    const float p = pivotY(cfg);
    const float axle = static_cast<float>(cornerIndex < 2 ? cfg.cgToFront : -cfg.cgToRear);
    const float sign = (cornerIndex == frontLeft || cornerIndex == rearLeft) ? 1.0f : -1.0f;
    return {axle + (cornerIndex < 2 ? 0.16f : -0.16f), sign * (p + 0.09f), -0.10f};
}
V3 caliperHoseLocal(float radius) {
    return {-radius * 0.14f, 0.0f, radius * 0.45f + 0.071f};
}
// Phase 7B steering mechanism constants and layout. The visual steering ratio
// is a fixed mechanical ratio (~2.6 turns lock-to-lock for maxSteerAngle 0.55
// rad, or ~1.3 turns per lock) and the rack travel is derived from the
// effective steering-arm length at the front upright tie point. The
// simulation's bicycle-equivalent front steer angle (VehicleState::steerAngle)
// drives the wheel/column/pinion rotation and rack translation; per-wheel
// Ackermann/toe angles pose the outer tie-rod ball joints through the uprights.
constexpr float kSteeringRatio = 15.0f;
constexpr float kRackTravelPerSteerRad = 0.105f;
constexpr float kRackInnerNeutralY = 0.36f;
constexpr float kSteeringWheelRadius = 0.175f;
constexpr float kWheelRimTubeRadius = 0.016f;

struct SteeringLayout {
    float rackX{}, rackZ{}, rackPinionY{}, rackInnerY{};
    V3 pinionCenter{}, lowerJoint{}, cabinJoint{}, wheelHub{};
    V3 pinionAxis{}, intermediateAxis{}, upperAxis{}, wheelRight{}, wheelUp{};
    V3 dashCrossPoint{}, grommetCenter{}, supportBearing{};
    float dashCrossX{}, dashCrossTopZ{};
};

M4 rotateAroundAxis(V3 pivot, V3 axisIn, float angle) {
    const V3 a = unit(axisIn);
    const float c = std::cos(angle), s = std::sin(angle), t = 1.0f - c;
    const float x = a.x, y = a.y, z = a.z;
    M4 r = M4::identity();
    // Column-major rotation matrix from Rodrigues' formula.
    r.m[0] = t * x * x + c;
    r.m[1] = t * x * y + s * z;
    r.m[2] = t * x * z - s * y;
    r.m[4] = t * x * y - s * z;
    r.m[5] = t * y * y + c;
    r.m[6] = t * y * z + s * x;
    r.m[8] = t * x * z + s * y;
    r.m[9] = t * y * z - s * x;
    r.m[10] = t * z * z + c;
    r.m[12] = pivot.x - (r.m[0] * pivot.x + r.m[4] * pivot.y + r.m[8] * pivot.z);
    r.m[13] = pivot.y - (r.m[1] * pivot.x + r.m[5] * pivot.y + r.m[9] * pivot.z);
    r.m[14] = pivot.z - (r.m[2] * pivot.x + r.m[6] * pivot.y + r.m[10] * pivot.z);
    return r;
}

SteeringLayout makeSteeringLayout(const VehicleConfig& cfg, const VisualEngineInfo& info) {
    SteeringLayout s;
    const float f = static_cast<float>(cfg.cgToFront);
    const float r = -static_cast<float>(cfg.cgToRear);
    const float toe = f - 0.60f;
    const V3 engineOrigin = engineMount(cfg, info);
    float forwardStation = 0.0f;
    for (int i = 0; i < info.count && i < 16; ++i)
        forwardStation = std::max(forwardStation, static_cast<float>(info.station[i]));
    const float firewall = std::max(r + 0.93f, engineOrigin.x + forwardStation + 0.37f);
    s.rackX = f + 0.12f;
    s.rackZ = -0.16f;
    s.rackPinionY = 0.20f;
    s.rackInnerY = kRackInnerNeutralY;
    s.dashCrossTopZ = 0.02f + 0.5f * 0.045f;
    const float roofFrontX = toe - 0.28f;
    const float dashT = (0.02f + 0.26f) / (0.31f + 0.26f);
    s.dashCrossX = toe + (roofFrontX - toe) * dashT;
    s.dashCrossPoint = {s.dashCrossX, 0.34f, s.dashCrossTopZ};
    s.wheelHub = {firewall + (toe - firewall) * 0.55f, 0.34f, 0.145f};
    s.pinionCenter = {s.rackX, s.rackPinionY, s.rackZ + 0.045f};
    s.lowerJoint = {s.rackX, s.rackPinionY, s.rackZ + 0.085f};
    s.cabinJoint = {toe - 0.19f, 0.34f, 0.105f};
    s.pinionAxis = unit(s.lowerJoint - s.pinionCenter);
    s.intermediateAxis = unit(s.cabinJoint - s.lowerJoint);
    s.upperAxis = unit(s.wheelHub - s.cabinJoint);
    const float dashTAlong = (s.dashCrossX - s.lowerJoint.x) /
                            (s.cabinJoint.x - s.lowerJoint.x);
    s.grommetCenter = s.lowerJoint + (s.cabinJoint - s.lowerJoint) * dashTAlong;
    s.supportBearing = s.cabinJoint + s.upperAxis * 0.038f;
    const V3 upRef = std::abs(s.upperAxis.z) > 0.92f ? V3{1, 0, 0} : V3{0, 0, 1};
    s.wheelRight = unit(cross(upRef, s.upperAxis));
    s.wheelUp = cross(s.upperAxis, s.wheelRight);
    return s;
}

struct SteeringKinematics {
    float steerAngle{};
    float wheelAngle{};
    float rackTravelY{};
    std::array<V3, 2> innerJoint{};
};

SteeringKinematics steeringKinematics(const VehicleConfig& cfg, const SteeringLayout& layout,
                                      const VehicleState& vehicle) {
    SteeringKinematics k;
    const float maxSteer = static_cast<float>(std::clamp(cfg.maxSteerAngle, 0.05, 1.25));
    const float steerRaw = static_cast<float>(std::isfinite(vehicle.steerAngle) ? vehicle.steerAngle : 0.0);
    // Keep a small margin over the configured limit for bump/transient states,
    // while clamping so a corrupted state can never produce runaway geometry.
    k.steerAngle = std::clamp(steerRaw, -maxSteer * 1.05f, maxSteer * 1.05f);
    k.wheelAngle = k.steerAngle * kSteeringRatio;
    k.rackTravelY = k.steerAngle * kRackTravelPerSteerRad;
    k.innerJoint[0] = {layout.rackX, layout.rackInnerY + k.rackTravelY, layout.rackZ};
    k.innerJoint[1] = {layout.rackX, -layout.rackInnerY + k.rackTravelY, layout.rackZ};
    return k;
}

// Shared engine-bay anchors used by the static mesh, dynamic mesh and part
// descriptors so accessory pulleys, belts, sumps and mounts stay aligned.
struct EngineVisualLayout {
    V3 origin{};
    bool inlineLayout{false}, opposed{false}, vLayout{false};
    float bore{0.0845f}, deck{0.0f};
    float minStation{0.0f}, maxStation{0.0f}, inlineLength{0.0f};
    float x0{0.0f}, x1{0.0f};
    float plenumZ{0.0f}, lengthX{0.0f};
    float intakeRadius{0.0f}, headerRadius{0.0f}, throatRadius{0.0f};
    float airboxRadius{0.0f}, tailRadius{0.0f}, mufflerRadius{0.0f};
    float pulleyX{0.0f}, crankPulleyRadius{0.0f};
    V3 crankPulley{}, waterPumpPulley{}, alternatorPulley{};
    float waterPumpPulleyRadius{0.0f}, alternatorPulleyRadius{0.0f};
    V3 waterPumpBody{}, alternatorBody{}, starterBody{};
};

EngineVisualLayout engineVisualLayout(const VehicleConfig& cfg, const VisualEngineInfo& info) {
    EngineVisualLayout l;
    if (info.count <= 0) return l;
    l.origin = engineMount(cfg, info);
    l.bore = static_cast<float>(info.bore > 0.0 ? info.bore : 0.0845);
    l.inlineLayout = std::abs(info.bankAngle) < 1e-6;
    l.opposed = std::abs(info.bankAngle) > 150.0;
    l.vLayout = !l.inlineLayout && !l.opposed;
    l.deck = static_cast<float>(info.rod + 0.5 * info.stroke) + 0.028f;
    float minStation = 0.0f, maxStation = 0.0f;
    for (int i = 0; i < info.count && i < 16; ++i) {
        const float station = static_cast<float>(info.station[i]);
        if (i == 0) minStation = maxStation = station;
        else {
            minStation = std::min(minStation, station);
            maxStation = std::max(maxStation, station);
        }
    }
    l.minStation = minStation;
    l.maxStation = maxStation;
    l.inlineLength = maxStation - minStation + 0.16f;
    l.x0 = l.origin.x + minStation - 0.045f;
    l.x1 = l.origin.x + maxStation + 0.045f;
    l.plenumZ = l.origin.z + (l.opposed ? 0.23f : l.deck + 0.12f);
    l.lengthX = std::max(0.24f, l.inlineLength);
    l.intakeRadius = static_cast<float>(info.intakeDiameter * 0.5 + 0.0015);
    l.headerRadius = static_cast<float>(info.exhaustDiameter * 0.5 + 0.0015);
    l.throatRadius = static_cast<float>(info.throttleDiameter * 0.5 + 0.0025);
    l.airboxRadius = static_cast<float>(info.airboxDiameter * 0.5 + 0.0015);
    l.tailRadius = static_cast<float>(info.tailDiameter * 0.5 + 0.0015);
    l.mufflerRadius = static_cast<float>(info.mufflerDiameter * 0.5 + 0.003);
    l.pulleyX = l.origin.x + maxStation + 0.088f;
    l.crankPulleyRadius = std::max(0.048f, l.bore * 0.72f);
    l.crankPulley = {l.pulleyX, 0.0f, l.origin.z};
    l.waterPumpPulley = {l.pulleyX + 0.004f, -0.035f, l.origin.z + 0.118f};
    l.waterPumpPulleyRadius = std::max(0.030f, l.crankPulleyRadius * 0.55f);
    l.alternatorPulley = {l.pulleyX + 0.004f, -0.150f, l.origin.z + 0.070f};
    l.alternatorPulleyRadius = std::max(0.026f, l.crankPulleyRadius * 0.48f);
    l.waterPumpBody = {l.pulleyX + 0.051f, l.waterPumpPulley.y, l.waterPumpPulley.z};
    l.alternatorBody = {l.pulleyX + 0.061f, l.alternatorPulley.y, l.alternatorPulley.z};
    l.starterBody = {l.origin.x + minStation - 0.070f, -0.155f, l.origin.z - 0.015f};
    return l;
}

// Extruded serpentine belt around circular pulleys in the YZ plane. The belt
// centreline is the convex hull of sampled pulley circles, meshed as a dark
// closed strip with a small cross-section.
void addDriveBelt(Builder& b, float planeX,
                  const std::vector<std::pair<std::pair<float, float>, float>>& circles,
                  float width, float thickness, Color color, int samplesPerCircle) {
    if (circles.size() < 2 || samplesPerCircle < 4) return;
    struct P2 { float y, z; };
    std::vector<P2> pts;
    for (const auto& circle : circles) {
        for (int i = 0; i < samplesPerCircle; ++i) {
            const float a = 6.283185307f * static_cast<float>(i) /
                            static_cast<float>(samplesPerCircle);
            pts.push_back({circle.first.first + std::cos(a) * circle.second,
                           circle.first.second + std::sin(a) * circle.second});
        }
    }
    if (pts.size() < 3) return;
    std::sort(pts.begin(), pts.end(), [](const P2& a, const P2& c) {
        return a.y < c.y || (a.y == c.y && a.z < c.z);
    });
    const auto cross2 = [](const P2& o, const P2& a, const P2& c) {
        return (a.y - o.y) * (c.z - o.z) - (a.z - o.z) * (c.y - o.y);
    };
    std::vector<P2> hull;
    for (const auto& p : pts) {
        while (hull.size() >= 2 && cross2(hull[hull.size() - 2], hull.back(), p) <= 0.0f)
            hull.pop_back();
        hull.push_back(p);
    }
    const std::size_t lower = hull.size();
    for (int i = static_cast<int>(pts.size()) - 2; i >= 0; --i) {
        const P2& p = pts[static_cast<std::size_t>(i)];
        while (hull.size() > lower && cross2(hull[hull.size() - 2], hull.back(), p) <= 0.0f)
            hull.pop_back();
        hull.push_back(p);
    }
    if (!hull.empty()) hull.pop_back();
    for (std::size_t i = 0; i < hull.size(); ++i) {
        const P2 a = hull[i], c = hull[(i + 1) % hull.size()];
        const float dy = c.y - a.y, dz = c.z - a.z;
        const float len = std::sqrt(dy * dy + dz * dz);
        if (len < 1e-6f) continue;
        const V3 dir{0.0f, dy / len, dz / len};
        const V3 xAxis{1.0f, 0.0f, 0.0f};
        const V3 normal = unit(cross(xAxis, dir));
        const M4 rot = orientedBasis(dir, normal, xAxis);
        b.box({planeX, (a.y + c.y) * 0.5f, (a.z + c.z) * 0.5f},
              {len * 0.5f + thickness * 0.35f, thickness * 0.5f, width * 0.5f},
              color, rot);
    }
}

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

VehicleFrameSpec vehicleFrameSpec(const VehicleConfig& cfg, const VisualEngineInfo& info) {
    VehicleFrameSpec spec;
    const unsigned nodeFlagsGusset = frameJoint(VehicleFrameJointFlag::gusset);
    const unsigned nodeFlagsFlange = frameJoint(VehicleFrameJointFlag::boltedFlange);
    const unsigned nodeFlagsEndCap = frameJoint(VehicleFrameJointFlag::endCap);
    const unsigned nodeFlagsTower = frameJoint(VehicleFrameJointFlag::towerCrown);
    const unsigned nodeFlagsPickup = frameJoint(VehicleFrameJointFlag::pickupClevis);
    const unsigned nodeFlagsMount = frameJoint(VehicleFrameJointFlag::mountBracket);

    const float f = static_cast<float>(cfg.cgToFront);
    const float r = -static_cast<float>(cfg.cgToRear);
    const float track = static_cast<float>(cfg.trackWidth);
    const float halfTrack = track * 0.5f;
    const float wheelRadius = static_cast<float>(cfg.tire.radius);
    const float cgHeight = static_cast<float>(cfg.cgHeight);
    const float p = pivotY(cfg);
    const float railY = p;
    const float sillY = track * 0.39f;
    const float tunnelY = std::max(0.12f, track * 0.112f);
    const float roofY = sillY * 0.87f;
    const float bumperHalfY = sillY + 0.09f;
    const float sillZ = -0.26f;
    const float railZ = -0.235f;
    const float upperZ = -0.04f;
    const float crownZ = 0.172f;
    const float roofFrontZ = 0.31f;
    const float roofRearZ = 0.35f;
    const float dashZ = 0.02f;
    const float headerZ = 0.215f;
    const float toe = f - 0.60f;
    const V3 engineOrigin = engineMount(cfg, info);
    float forwardStation = 0.0f;
    for (int i = 0; i < info.count && i < 16; ++i)
        forwardStation = std::max(forwardStation, static_cast<float>(info.station[i]));
    const float firewall = std::max(r + 0.93f, engineOrigin.x + forwardStation + 0.37f);
    const float cabinMidX = 0.5f * (toe + firewall);
    const float frontRoofX = toe - 0.28f;
    const float rearRoofX = firewall;
    const float frontCrashRootX = f + 0.42f;
    const float frontCrashMidX = f + 0.52f;
    const float frontBumperX = f + 0.77f;
    const float frontCoolingCrossX = frontCrashRootX;
    const float frontCrashCrossX = frontCrashMidX;
    (void)frontCoolingCrossX;
    (void)frontCrashCrossX;
    const float rearRailTipX = r - 0.56f;
    const float rearBumperX = r - 0.90f;
    const float rearCrashZ = -0.325f;
    const float mountX = std::clamp(engineOrigin.x + 0.09f,
                                    r + 0.20f + 0.08f, firewall - 0.08f);
    const float engineMountZ = engineOrigin.z - 0.0775f;

    const auto addNode = [&](std::string id, V3 position, unsigned flags = 0u) {
        for (const auto& existing : spec.nodes)
            if (existing.id == id)
                throw std::runtime_error("duplicate frame node id: " + id);
        const int index = static_cast<int>(spec.nodes.size());
        spec.nodes.push_back({std::move(id), position, flags});
        return index;
    };
    const auto addMember = [&](std::string id, std::string partId, int nodeA, int nodeB,
                               VehicleFrameMemberRole role, VehicleFrameMemberShape shape,
                               float width, float height, float bevel, std::string material) {
        if (nodeA < 0 || nodeB < 0 || nodeA >= static_cast<int>(spec.nodes.size()) ||
            nodeB >= static_cast<int>(spec.nodes.size()) || nodeA == nodeB)
            throw std::runtime_error("invalid frame member nodes: " + id);
        if (!std::isfinite(width) || !std::isfinite(height) || !std::isfinite(bevel) ||
            width <= 0.0f || height <= 0.0f || bevel < 0.0f)
            throw std::runtime_error("invalid frame member cross-section: " + id);
        spec.members.push_back({std::move(id), std::move(partId), nodeA, nodeB,
                                spec.nodes[static_cast<std::size_t>(nodeA)].position,
                                spec.nodes[static_cast<std::size_t>(nodeB)].position,
                                role, shape, width, height, bevel, std::move(material)});
    };
    const auto addBoxZone = [&](std::string id, VehicleFrameClearanceCategory category,
                                V3 lo, V3 hi) {
        VehicleFrameClearanceZone zone;
        zone.id = std::move(id);
        zone.category = category;
        zone.kind = VehicleFrameClearanceKind::box;
        zone.min = {std::min(lo.x, hi.x), std::min(lo.y, hi.y), std::min(lo.z, hi.z)};
        zone.max = {std::max(lo.x, hi.x), std::max(lo.y, hi.y), std::max(lo.z, hi.z)};
        spec.clearanceZones.push_back(std::move(zone));
    };
    const auto addCapsuleZone = [&](std::string id, VehicleFrameClearanceCategory category,
                                    V3 a, V3 b, float radius) {
        VehicleFrameClearanceZone zone;
        zone.id = std::move(id);
        zone.category = category;
        zone.kind = VehicleFrameClearanceKind::capsule;
        zone.a = a;
        zone.b = b;
        zone.radius = radius;
        spec.clearanceZones.push_back(std::move(zone));
    };

    const bool opposedEngineLayout = std::abs(info.bankAngle) > 150.0;
    const std::array<float, 2> sideSign{{1.0f, -1.0f}};
    const std::array<const char*, 2> sideName{{"left", "right"}};
    const std::array<const char*, 2> frontCorner{{"fl", "fr"}};
    const std::array<const char*, 2> rearCorner{{"rl", "rr"}};

    // --- Cabin floor, sills, tunnel and open roof frame ---
    std::array<int, 2> sillFront{}, sillMid{}, sillRear{}, tunnelFront{}, tunnelMid{}, tunnelRear{};
    std::array<int, 2> roofFront{}, roofRear{}, pillarDash{}, uprightHeader{};
    std::array<int, 2> frontRailRoot{}, frontUpperRoot{}, frontLowCg{}, frontLowAway{};
    std::array<int, 2> frontUpCg{}, frontUpAway{}, frontTowerCg{}, frontTowerAway{};
    std::array<int, 2> frontCrashRoot{}, frontCrashMid{}, frontCrashTip{}, frontBumperEnd{};
    std::array<int, 2> rearRailRoot{}, rearUpperRoot{}, rearEngineStation{}, rearUpperEngineStation{};
    std::array<int, 2> rearLowCg{}, rearLowAway{}, rearUpCg{}, rearUpAway{};
    std::array<int, 2> rearTowerCg{}, rearTowerAway{}, rearRailTip{}, rearCrashTip{}, rearBumperEnd{};
    std::array<int, 2> engineMountNode{};
    std::array<int, 2> engineMountTopNode{}, engineMountInboardNode{}, engineMountDropNode{};

    for (int side = 0; side < 2; ++side) {
        const float sign = sideSign[static_cast<std::size_t>(side)];
        const std::string suffix = sideName[static_cast<std::size_t>(side)];
        const std::string fCorner = frontCorner[static_cast<std::size_t>(side)];
        const std::string rCorner = rearCorner[static_cast<std::size_t>(side)];
        const float ySill = sign * sillY;
        const float yTunnel = sign * tunnelY;
        const float yRail = sign * railY;
        const float yRoof = sign * roofY;
        const float yBumper = sign * bumperHalfY;

        sillFront[static_cast<std::size_t>(side)] =
            addNode("sill_front_" + suffix, {toe, ySill, sillZ}, nodeFlagsGusset);
        sillMid[static_cast<std::size_t>(side)] =
            addNode("sill_mid_" + suffix, {cabinMidX, ySill, sillZ}, nodeFlagsGusset);
        sillRear[static_cast<std::size_t>(side)] =
            addNode("sill_rear_" + suffix, {firewall, ySill, sillZ}, nodeFlagsGusset);
        tunnelFront[static_cast<std::size_t>(side)] =
            addNode("tunnel_front_" + suffix, {toe, yTunnel, sillZ}, nodeFlagsGusset);
        tunnelMid[static_cast<std::size_t>(side)] =
            addNode("tunnel_mid_" + suffix, {cabinMidX, yTunnel, sillZ}, nodeFlagsGusset);
        tunnelRear[static_cast<std::size_t>(side)] =
            addNode("tunnel_rear_" + suffix, {firewall, yTunnel, sillZ}, nodeFlagsGusset);
        roofFront[static_cast<std::size_t>(side)] =
            addNode("roof_front_" + suffix, {frontRoofX, yRoof, roofFrontZ}, nodeFlagsGusset);
        roofRear[static_cast<std::size_t>(side)] =
            addNode("roof_rear_" + suffix, {rearRoofX, yRoof, roofRearZ}, nodeFlagsGusset);
        const V3 sillFrontPos{toe, ySill, sillZ};
        const V3 roofFrontPos{frontRoofX, yRoof, roofFrontZ};
        const float dashT = (dashZ - sillZ) / (roofFrontZ - sillZ);
        pillarDash[static_cast<std::size_t>(side)] = addNode(
            "pillar_dash_" + suffix, sillFrontPos + (roofFrontPos - sillFrontPos) * dashT,
            nodeFlagsGusset);
        const V3 sillRearPos{firewall, ySill, sillZ};
        const V3 roofRearPos{rearRoofX, yRoof, roofRearZ};
        const float headerT = (headerZ - sillZ) / (roofRearZ - sillZ);
        uprightHeader[static_cast<std::size_t>(side)] = addNode(
            "upright_header_" + suffix, sillRearPos + (roofRearPos - sillRearPos) * headerT,
            nodeFlagsGusset);
        frontRailRoot[static_cast<std::size_t>(side)] =
            addNode("front_rail_root_" + suffix, {toe, yRail, railZ}, nodeFlagsGusset);
        frontUpperRoot[static_cast<std::size_t>(side)] =
            addNode("front_upper_root_" + suffix, {toe, yRail, upperZ}, nodeFlagsGusset);
        frontLowCg[static_cast<std::size_t>(side)] = addNode(
            "front_low_cg_" + suffix, {f - 0.20f, yRail, railZ}, nodeFlagsPickup | nodeFlagsGusset);
        frontLowAway[static_cast<std::size_t>(side)] = addNode(
            "front_low_away_" + suffix, {f + 0.20f, yRail, railZ}, nodeFlagsPickup | nodeFlagsGusset);
        frontUpCg[static_cast<std::size_t>(side)] = addNode(
            "front_up_cg_" + suffix, {f - 0.16f, yRail, upperZ}, nodeFlagsPickup | nodeFlagsGusset);
        frontUpAway[static_cast<std::size_t>(side)] = addNode(
            "front_up_away_" + suffix, {f + 0.16f, yRail, upperZ}, nodeFlagsPickup | nodeFlagsGusset);
        frontTowerCg[static_cast<std::size_t>(side)] = addNode(
            "front_tower_cg_" + suffix, {f - 0.085f, yRail, crownZ}, nodeFlagsTower | nodeFlagsGusset);
        frontTowerAway[static_cast<std::size_t>(side)] = addNode(
            "front_tower_away_" + suffix, {f + 0.085f, yRail, crownZ}, nodeFlagsTower | nodeFlagsGusset);
        frontCrashRoot[static_cast<std::size_t>(side)] = addNode(
            "front_crash_root_" + suffix, {frontCrashRootX, yRail, railZ},
            nodeFlagsFlange | nodeFlagsGusset);
        frontCrashMid[static_cast<std::size_t>(side)] = addNode(
            "front_crash_mid_" + suffix, {frontCrashMidX, yRail, railZ},
            nodeFlagsFlange | nodeFlagsGusset);
        frontCrashTip[static_cast<std::size_t>(side)] = addNode(
            "front_crash_tip_" + suffix, {frontBumperX, yRail, railZ},
            nodeFlagsFlange | nodeFlagsGusset);
        frontBumperEnd[static_cast<std::size_t>(side)] = addNode(
            "front_bumper_end_" + suffix, {frontBumperX, yBumper, railZ}, nodeFlagsEndCap);

        rearRailRoot[static_cast<std::size_t>(side)] = addNode(
            "rear_rail_root_" + suffix, {firewall, yRail, railZ}, nodeFlagsGusset);
        rearUpperRoot[static_cast<std::size_t>(side)] = addNode(
            "rear_upper_root_" + suffix, {firewall, yRail, upperZ}, nodeFlagsGusset);
        rearEngineStation[static_cast<std::size_t>(side)] = addNode(
            "rear_engine_station_" + suffix, {mountX, yRail, railZ},
            nodeFlagsMount | nodeFlagsGusset);
        rearUpperEngineStation[static_cast<std::size_t>(side)] = addNode(
            "rear_upper_engine_station_" + suffix, {mountX, yRail, upperZ},
            nodeFlagsMount | nodeFlagsGusset);
        rearLowCg[static_cast<std::size_t>(side)] = addNode(
            "rear_low_cg_" + suffix, {r + 0.20f, yRail, railZ}, nodeFlagsPickup | nodeFlagsGusset);
        rearLowAway[static_cast<std::size_t>(side)] = addNode(
            "rear_low_away_" + suffix, {r - 0.20f, yRail, railZ}, nodeFlagsPickup | nodeFlagsGusset);
        rearUpCg[static_cast<std::size_t>(side)] = addNode(
            "rear_up_cg_" + suffix, {r + 0.16f, yRail, upperZ}, nodeFlagsPickup | nodeFlagsGusset);
        rearUpAway[static_cast<std::size_t>(side)] = addNode(
            "rear_up_away_" + suffix, {r - 0.16f, yRail, upperZ}, nodeFlagsPickup | nodeFlagsGusset);
        rearTowerCg[static_cast<std::size_t>(side)] = addNode(
            "rear_tower_cg_" + suffix, {r + 0.085f, yRail, crownZ}, nodeFlagsTower | nodeFlagsGusset);
        rearTowerAway[static_cast<std::size_t>(side)] = addNode(
            "rear_tower_away_" + suffix, {r - 0.085f, yRail, crownZ}, nodeFlagsTower | nodeFlagsGusset);
        rearRailTip[static_cast<std::size_t>(side)] = addNode(
            "rear_rail_tip_" + suffix, {rearRailTipX, yRail, railZ},
            nodeFlagsFlange | nodeFlagsGusset);
        rearCrashTip[static_cast<std::size_t>(side)] = addNode(
            "rear_crash_tip_" + suffix, {rearBumperX, yRail, rearCrashZ},
            nodeFlagsFlange | nodeFlagsGusset);
        rearBumperEnd[static_cast<std::size_t>(side)] = addNode(
            "rear_bumper_end_" + suffix, {rearBumperX, yBumper, rearCrashZ}, nodeFlagsEndCap);
        engineMountNode[static_cast<std::size_t>(side)] = addNode(
            "engine_mount_" + suffix, {mountX, sign * 0.095f, engineMountZ}, nodeFlagsMount);
        if (opposedEngineLayout) {
            engineMountTopNode[static_cast<std::size_t>(side)] = addNode(
                "engine_mount_bracket_top_" + suffix, {mountX, sign * railY, 0.130f},
                nodeFlagsMount | nodeFlagsGusset);
            engineMountInboardNode[static_cast<std::size_t>(side)] = addNode(
                "engine_mount_bracket_inboard_" + suffix, {mountX, sign * 0.145f, 0.130f},
                nodeFlagsGusset);
            engineMountDropNode[static_cast<std::size_t>(side)] = addNode(
                "engine_mount_bracket_drop_" + suffix, {mountX, sign * 0.145f, engineMountZ},
                nodeFlagsGusset);
        }

        // Cabin side sills, tunnel rails, pillars and roof rails.
        addMember("sill_" + suffix + "_front", "frame_sill_" + suffix,
                  sillFront[static_cast<std::size_t>(side)], sillMid[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::sill, VehicleFrameMemberShape::extrudedBox,
                  0.120f, 0.150f, 0.012f, "aluminium");
        addMember("sill_" + suffix + "_rear", "frame_sill_" + suffix,
                  sillMid[static_cast<std::size_t>(side)], sillRear[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::sill, VehicleFrameMemberShape::extrudedBox,
                  0.120f, 0.150f, 0.012f, "aluminium");
        addMember("tunnel_" + suffix + "_front", "frame_tunnel_" + suffix,
                  tunnelFront[static_cast<std::size_t>(side)], tunnelMid[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::tunnelRail, VehicleFrameMemberShape::extrudedBox,
                  0.045f, 0.115f, 0.008f, "aluminium");
        addMember("tunnel_" + suffix + "_rear", "frame_tunnel_" + suffix,
                  tunnelMid[static_cast<std::size_t>(side)], tunnelRear[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::tunnelRail, VehicleFrameMemberShape::extrudedBox,
                  0.045f, 0.115f, 0.008f, "aluminium");
        addMember("a_pillar_" + suffix + "_lower", "frame_a_pillar_" + suffix,
                  sillFront[static_cast<std::size_t>(side)], pillarDash[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::cabinPillar, VehicleFrameMemberShape::extrudedBox,
                  0.070f, 0.060f, 0.010f, "aluminium");
        addMember("a_pillar_" + suffix + "_upper", "frame_a_pillar_" + suffix,
                  pillarDash[static_cast<std::size_t>(side)], roofFront[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::cabinPillar, VehicleFrameMemberShape::extrudedBox,
                  0.070f, 0.060f, 0.010f, "aluminium");
        addMember("c_pillar_" + suffix + "_lower", "frame_c_pillar_" + suffix,
                  sillRear[static_cast<std::size_t>(side)], uprightHeader[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::cabinPillar, VehicleFrameMemberShape::extrudedBox,
                  0.065f, 0.060f, 0.010f, "aluminium");
        addMember("c_pillar_" + suffix + "_upper", "frame_c_pillar_" + suffix,
                  uprightHeader[static_cast<std::size_t>(side)], roofRear[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::cabinPillar, VehicleFrameMemberShape::extrudedBox,
                  0.065f, 0.060f, 0.010f, "aluminium");
        addMember("roof_rail_" + suffix, "frame_roof_rail_" + suffix,
                  roofFront[static_cast<std::size_t>(side)], roofRear[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::roofRail, VehicleFrameMemberShape::extrudedBox,
                  0.055f, 0.055f, 0.010f, "aluminium");

        // Sill to bay rail transitions and bay uprights.
        addMember("front_sill_transition_" + suffix, "frame_front_sill_transition_" + suffix,
                  sillFront[static_cast<std::size_t>(side)], frontRailRoot[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.085f, 0.095f, 0.010f, "aluminium");
        addMember("front_bay_post_" + suffix, "frame_front_bay_post_" + suffix,
                  frontRailRoot[static_cast<std::size_t>(side)], frontUpperRoot[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crossMember, VehicleFrameMemberShape::extrudedBox,
                  0.048f, 0.048f, 0.008f, "aluminium");
        addMember("rear_sill_transition_" + suffix, "frame_rear_sill_transition_" + suffix,
                  sillRear[static_cast<std::size_t>(side)], rearRailRoot[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.085f, 0.095f, 0.010f, "aluminium");
        addMember("rear_bay_post_" + suffix, "frame_rear_bay_post_" + suffix,
                  rearRailRoot[static_cast<std::size_t>(side)], rearUpperRoot[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crossMember, VehicleFrameMemberShape::extrudedBox,
                  0.048f, 0.048f, 0.008f, "aluminium");

        // Front longitudinal rails and crash structure.
        addMember("front_lower_rail_" + suffix + "_root_cg", "frame_front_rail_" + suffix,
                  frontRailRoot[static_cast<std::size_t>(side)], frontLowCg[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.075f, 0.095f, 0.012f, "aluminium");
        addMember("front_lower_rail_" + suffix + "_cg_away", "frame_front_rail_" + suffix,
                  frontLowCg[static_cast<std::size_t>(side)], frontLowAway[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.075f, 0.095f, 0.012f, "aluminium");
        addMember("front_lower_rail_" + suffix + "_away_crash", "frame_front_rail_" + suffix,
                  frontLowAway[static_cast<std::size_t>(side)], frontCrashRoot[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.075f, 0.095f, 0.012f, "aluminium");
        addMember("front_upper_rail_" + suffix + "_root_cg", "frame_front_upper_rail_" + suffix,
                  frontUpperRoot[static_cast<std::size_t>(side)], frontUpCg[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.050f, 0.032f, 0.008f, "aluminium");
        addMember("front_crash_box_" + suffix + "_root_mid", "frame_front_crash_box_" + suffix,
                  frontCrashRoot[static_cast<std::size_t>(side)], frontCrashMid[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crashBox, VehicleFrameMemberShape::crashBox,
                  0.078f, 0.084f, 0.020f, "aluminium");
        addMember("front_crash_box_" + suffix + "_mid_tip", "frame_front_crash_box_" + suffix,
                  frontCrashMid[static_cast<std::size_t>(side)], frontCrashTip[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crashBox, VehicleFrameMemberShape::crashBox,
                  0.078f, 0.084f, 0.020f, "aluminium");
        addMember("front_bumper_wing_" + suffix, "frame_front_bumper_beam",
                  frontCrashTip[static_cast<std::size_t>(side)], frontBumperEnd[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::bumperBeam, VehicleFrameMemberShape::extrudedBox,
                  0.075f, 0.095f, 0.016f, "aluminium");

        // Front shock tower portal (tube legs and extruded crown bridge).
        addMember("front_tower_" + suffix + "_post_cg", "frame_damper_tower_" + fCorner,
                  frontLowCg[static_cast<std::size_t>(side)], frontUpCg[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crossMember, VehicleFrameMemberShape::extrudedBox,
                  0.052f, 0.044f, 0.008f, "aluminium");
        addMember("front_tower_" + suffix + "_up_cg", "frame_damper_tower_" + fCorner,
                  frontUpCg[static_cast<std::size_t>(side)], frontTowerCg[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::diagonalBrace, VehicleFrameMemberShape::tube,
                  0.040f, 0.040f, 0.0f, "aluminium");
        addMember("front_tower_" + suffix + "_post_away", "frame_damper_tower_" + fCorner,
                  frontLowAway[static_cast<std::size_t>(side)], frontUpAway[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crossMember, VehicleFrameMemberShape::extrudedBox,
                  0.052f, 0.044f, 0.008f, "aluminium");
        addMember("front_tower_" + suffix + "_up_away", "frame_damper_tower_" + fCorner,
                  frontUpAway[static_cast<std::size_t>(side)], frontTowerAway[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::diagonalBrace, VehicleFrameMemberShape::tube,
                  0.040f, 0.040f, 0.0f, "aluminium");
        addMember("front_tower_" + suffix + "_bridge", "frame_damper_tower_" + fCorner,
                  frontTowerCg[static_cast<std::size_t>(side)], frontTowerAway[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::diagonalBrace, VehicleFrameMemberShape::extrudedBox,
                  0.052f, 0.045f, 0.009f, "cast_aluminium");

        // Rear longitudinal rails, engine bay upper rails and crash structure.
        addMember("rear_lower_rail_" + suffix + "_root_engine", "frame_rear_rail_" + suffix,
                  rearRailRoot[static_cast<std::size_t>(side)], rearEngineStation[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.038f, 0.085f, 0.009f, "aluminium");
        addMember("rear_lower_rail_" + suffix + "_engine_cg", "frame_rear_rail_" + suffix,
                  rearEngineStation[static_cast<std::size_t>(side)], rearLowCg[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.038f, 0.085f, 0.009f, "aluminium");
        addMember("rear_lower_rail_" + suffix + "_cg_away", "frame_rear_rail_" + suffix,
                  rearLowCg[static_cast<std::size_t>(side)], rearLowAway[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.038f, 0.085f, 0.009f, "aluminium");
        addMember("rear_lower_rail_" + suffix + "_away_tip", "frame_rear_rail_" + suffix,
                  rearLowAway[static_cast<std::size_t>(side)], rearRailTip[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.038f, 0.085f, 0.009f, "aluminium");
        addMember("rear_upper_rail_" + suffix + "_root_engine", "frame_rear_upper_rail_" + suffix,
                  rearUpperRoot[static_cast<std::size_t>(side)], rearUpperEngineStation[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.050f, 0.032f, 0.008f, "aluminium");
        addMember("rear_upper_rail_" + suffix + "_engine_cg", "frame_rear_upper_rail_" + suffix,
                  rearUpperEngineStation[static_cast<std::size_t>(side)], rearUpCg[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::mainRail, VehicleFrameMemberShape::extrudedBox,
                  0.050f, 0.032f, 0.008f, "aluminium");
        addMember("rear_engine_post_" + suffix, "frame_rear_engine_post_" + suffix,
                  rearEngineStation[static_cast<std::size_t>(side)], rearUpperEngineStation[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crossMember, VehicleFrameMemberShape::extrudedBox,
                  0.048f, 0.048f, 0.008f, "aluminium");
        if (opposedEngineLayout) {
            addMember("engine_mount_arm_" + suffix + "_top_post", "frame_engine_mount_arm_" + suffix,
                      rearUpperEngineStation[static_cast<std::size_t>(side)], engineMountTopNode[static_cast<std::size_t>(side)],
                      VehicleFrameMemberRole::mountBracket, VehicleFrameMemberShape::extrudedBox,
                      0.040f, 0.038f, 0.008f, "cast_aluminium");
            addMember("engine_mount_arm_" + suffix + "_top_beam", "frame_engine_mount_arm_" + suffix,
                      engineMountTopNode[static_cast<std::size_t>(side)], engineMountInboardNode[static_cast<std::size_t>(side)],
                      VehicleFrameMemberRole::mountBracket, VehicleFrameMemberShape::extrudedBox,
                      0.040f, 0.038f, 0.008f, "cast_aluminium");
            addMember("engine_mount_arm_" + suffix + "_drop", "frame_engine_mount_arm_" + suffix,
                      engineMountInboardNode[static_cast<std::size_t>(side)], engineMountDropNode[static_cast<std::size_t>(side)],
                      VehicleFrameMemberRole::mountBracket, VehicleFrameMemberShape::extrudedBox,
                      0.040f, 0.038f, 0.008f, "cast_aluminium");
            addMember("engine_mount_arm_" + suffix + "_lower_link", "frame_engine_mount_arm_" + suffix,
                      engineMountDropNode[static_cast<std::size_t>(side)], engineMountNode[static_cast<std::size_t>(side)],
                      VehicleFrameMemberRole::mountBracket, VehicleFrameMemberShape::extrudedBox,
                      0.040f, 0.038f, 0.008f, "cast_aluminium");
        } else {
            addMember("engine_mount_arm_" + suffix, "frame_engine_mount_arm_" + suffix,
                      rearEngineStation[static_cast<std::size_t>(side)], engineMountNode[static_cast<std::size_t>(side)],
                      VehicleFrameMemberRole::mountBracket, VehicleFrameMemberShape::extrudedBox,
                      0.044f, 0.040f, 0.009f, "cast_aluminium");
        }
        addMember("rear_crash_box_" + suffix, "frame_rear_crash_box_" + suffix,
                  rearRailTip[static_cast<std::size_t>(side)], rearCrashTip[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crashBox, VehicleFrameMemberShape::crashBox,
                  0.078f, 0.084f, 0.020f, "aluminium");
        addMember("rear_bumper_wing_" + suffix, "frame_rear_bumper_beam",
                  rearCrashTip[static_cast<std::size_t>(side)], rearBumperEnd[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::bumperBeam, VehicleFrameMemberShape::extrudedBox,
                  0.075f, 0.095f, 0.016f, "aluminium");

        // Rear shock tower portal.
        addMember("rear_tower_" + suffix + "_post_cg", "frame_damper_tower_" + rCorner,
                  rearLowCg[static_cast<std::size_t>(side)], rearUpCg[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crossMember, VehicleFrameMemberShape::extrudedBox,
                  0.052f, 0.044f, 0.008f, "aluminium");
        addMember("rear_tower_" + suffix + "_up_cg", "frame_damper_tower_" + rCorner,
                  rearUpCg[static_cast<std::size_t>(side)], rearTowerCg[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::diagonalBrace, VehicleFrameMemberShape::tube,
                  0.040f, 0.040f, 0.0f, "aluminium");
        addMember("rear_tower_" + suffix + "_post_away", "frame_damper_tower_" + rCorner,
                  rearLowAway[static_cast<std::size_t>(side)], rearUpAway[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::crossMember, VehicleFrameMemberShape::extrudedBox,
                  0.052f, 0.044f, 0.008f, "aluminium");
        addMember("rear_tower_" + suffix + "_up_away", "frame_damper_tower_" + rCorner,
                  rearUpAway[static_cast<std::size_t>(side)], rearTowerAway[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::diagonalBrace, VehicleFrameMemberShape::tube,
                  0.040f, 0.040f, 0.0f, "aluminium");
        addMember("rear_tower_" + suffix + "_bridge", "frame_damper_tower_" + rCorner,
                  rearTowerCg[static_cast<std::size_t>(side)], rearTowerAway[static_cast<std::size_t>(side)],
                  VehicleFrameMemberRole::diagonalBrace, VehicleFrameMemberShape::extrudedBox,
                  0.052f, 0.045f, 0.009f, "cast_aluminium");
    }

    // --- Transverse floor, cowl and bumper members between declared nodes ---
    addMember("floor_cross_front_left", "floor_crossmember_front",
              sillFront[0], tunnelFront[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.060f, 0.060f, 0.009f, "aluminium");
    addMember("floor_cross_front_center", "floor_crossmember_front",
              tunnelFront[1], tunnelFront[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.055f, 0.060f, 0.009f, "aluminium");
    addMember("floor_cross_front_right", "floor_crossmember_front",
              sillFront[1], tunnelFront[1], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.060f, 0.060f, 0.009f, "aluminium");
    addMember("floor_cross_mid_left", "floor_crossmember_mid",
              sillMid[0], tunnelMid[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.060f, 0.060f, 0.009f, "aluminium");
    addMember("floor_cross_mid_center", "floor_crossmember_mid",
              tunnelMid[1], tunnelMid[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.055f, 0.060f, 0.009f, "aluminium");
    addMember("floor_cross_mid_right", "floor_crossmember_mid",
              sillMid[1], tunnelMid[1], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.060f, 0.060f, 0.009f, "aluminium");
    addMember("floor_cross_rear_left", "floor_crossmember_rear",
              sillRear[0], tunnelRear[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.060f, 0.060f, 0.009f, "aluminium");
    addMember("floor_cross_rear_center", "floor_crossmember_rear",
              tunnelRear[1], tunnelRear[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.055f, 0.060f, 0.009f, "aluminium");
    addMember("floor_cross_rear_right", "floor_crossmember_rear",
              sillRear[1], tunnelRear[1], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.060f, 0.060f, 0.009f, "aluminium");
    addMember("roof_header_front", "frame_roof_header_front",
              roofFront[1], roofFront[0], VehicleFrameMemberRole::roofRail,
              VehicleFrameMemberShape::extrudedBox, 0.055f, 0.050f, 0.009f, "aluminium");
    addMember("roof_header_rear", "frame_roof_header_rear",
              roofRear[1], roofRear[0], VehicleFrameMemberRole::roofRail,
              VehicleFrameMemberShape::extrudedBox, 0.055f, 0.050f, 0.009f, "aluminium");
    addMember("dash_crossmember", "frame_dash_crossmember",
              pillarDash[1], pillarDash[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.050f, 0.045f, 0.008f, "aluminium");
    addMember("firewall_header", "frame_firewall_header",
              uprightHeader[1], uprightHeader[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.060f, 0.050f, 0.009f, "aluminium");

    addMember("front_cowl_cross", "frame_front_cowl_cross",
              frontUpperRoot[1], frontUpperRoot[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.055f, 0.052f, 0.009f, "aluminium");
    addMember("front_crossmember_arb", "frame_cross_brace_front",
              frontLowCg[1], frontLowCg[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.062f, 0.070f, 0.010f, "cast_aluminium");
    addMember("front_crossmember_rack", "frame_front_rack_cross",
              frontLowAway[1], frontLowAway[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.055f, 0.060f, 0.009f, "aluminium");
    addMember("front_cooling_cross", "frame_front_cooling_cross",
              frontCrashRoot[1], frontCrashRoot[0], VehicleFrameMemberRole::coolingSupport,
              VehicleFrameMemberShape::extrudedBox, 0.045f, 0.055f, 0.008f, "aluminium");
    addMember("front_crash_cross", "frame_front_crash_cross",
              frontCrashMid[1], frontCrashMid[0], VehicleFrameMemberRole::coolingSupport,
              VehicleFrameMemberShape::extrudedBox, 0.045f, 0.055f, 0.008f, "aluminium");
    addMember("front_bumper_center", "frame_front_bumper_beam",
              frontCrashTip[1], frontCrashTip[0], VehicleFrameMemberRole::bumperBeam,
              VehicleFrameMemberShape::extrudedBox, 0.075f, 0.095f, 0.016f, "aluminium");
    addMember("front_strut_brace", "frame_strut_brace_front",
              frontTowerAway[1], frontTowerAway[0], VehicleFrameMemberRole::diagonalBrace,
              VehicleFrameMemberShape::tube, 0.042f, 0.042f, 0.0f, "aluminium");

    addMember("rear_cowl_cross", "frame_rear_cowl_cross",
              rearUpperRoot[1], rearUpperRoot[0], VehicleFrameMemberRole::crossMember,
              VehicleFrameMemberShape::extrudedBox, 0.055f, 0.052f, 0.009f, "aluminium");
    addMember("rear_bumper_center", "frame_rear_bumper_beam",
              rearCrashTip[1], rearCrashTip[0], VehicleFrameMemberRole::bumperBeam,
              VehicleFrameMemberShape::extrudedBox, 0.075f, 0.095f, 0.016f, "aluminium");
    addMember("rear_strut_brace", "frame_strut_brace_rear",
              rearTowerAway[1], rearTowerAway[0], VehicleFrameMemberRole::diagonalBrace,
              VehicleFrameMemberShape::tube, 0.042f, 0.042f, 0.0f, "aluminium");

    // Root connectivity anchor is the left-mid sill node.
    spec.rootNode = sillMid[0];
    (void)rearRailRoot;
    (void)frontRailRoot;

    // --- Clearance zones (approximate packaging bounds from cfg/info) ---
    // 1. Wheel/tire swept boxes at the physical axle and track positions.
    for (int i = 0; i < 4; ++i) {
        const float side = (i == 0 || i == 2) ? 1.0f : -1.0f;
        const float axle = (i < 2) ? f : r;
        const float tireWidth = (i < 2) ? 0.235f : 0.295f;
        const float inner = halfTrack - tireWidth * 0.5f;
        const float outer = halfTrack + tireWidth * 0.5f;
        const float bottom = -cgHeight;
        const float top = -cgHeight + 2.0f * wheelRadius;
        const std::string corner = i == 0 ? "fl" : i == 1 ? "fr" : i == 2 ? "rl" : "rr";
        addBoxZone("tire_" + corner, VehicleFrameClearanceCategory::wheel,
                   {axle - wheelRadius, side > 0.0f ? inner : -outer, bottom},
                   {axle + wheelRadius, side > 0.0f ? outer : -inner, top});
    }

    // 2. Exhaust packaging zones mirror the visual exhaust layout formulas
    // (primary lanes, collectors, tail routes, resonators, mufflers, tips).
    {
        const bool inlineLayout = std::abs(info.bankAngle) < 1e-6;
        const bool opposed = std::abs(info.bankAngle) > 150.0;
        const bool vLayout = !inlineLayout && !opposed;
        const float bore = static_cast<float>(info.bore > 0.0 ? info.bore : 0.0845);
        const float deck = static_cast<float>(info.rod + 0.5 * info.stroke) + 0.028f;
        const float headerRadius = static_cast<float>(info.exhaustDiameter * 0.5 + 0.0015);
        const float tailRadius = static_cast<float>(info.tailDiameter * 0.5 + 0.0015);
        const float mufflerRadius = static_cast<float>(info.mufflerDiameter * 0.5 + 0.003);
        struct Port {
            V3 position;
            V3 direction;
            int bank;
        };
        std::array<std::vector<Port>, 2> ports;
        for (int i = 0; i < info.count && i < 16; ++i) {
            const float rot = static_cast<float>(info.bankAngleCyl[i]);
            const int bank = std::clamp(info.cylinderBank[i], 0, 1);
            const float sign = bank == 0 ? -1.0f : 1.0f;
            const V3 axis{0.0f, std::sin(rot), std::cos(rot)};
            const V3 outward{0.0f, sign * std::cos(rot), -sign * std::sin(rot)};
            const V3 base{engineOrigin.x + static_cast<float>(info.station[i]), 0.0f, engineOrigin.z};
            const V3 head = base + axis * (deck + 0.022f);
            const V3 port = head + outward * (bore * 0.68f);
            ports[static_cast<std::size_t>(bank)].push_back({port, outward, bank});
        }
        const float end = r - 0.88f;
        for (int bank = 0; bank < 2; ++bank) {
            auto& group = ports[static_cast<std::size_t>(bank)];
            if (group.empty()) continue;
            const float sign = bank == 0 ? -1.0f : 1.0f;
            const std::string bankLabel = std::to_string(bank);
            std::sort(group.begin(), group.end(), [](const Port& a, const Port& b) {
                return a.position.x < b.position.x;
            });
            const float lanePitch = 2.0f * headerRadius + 0.012f;
            const float laneOffset = vLayout ? 0.010f
                : std::abs(group.front().direction.y) * 0.055f;
            const float sideStart = std::max(std::abs(group.front().position.y) + laneOffset, 0.12f);
            const float laneZ = inlineLayout ? 0.05f
                : std::max(-0.24f, group.front().position.z +
                    (vLayout ? -0.135f : group.front().direction.z * 0.08f));
            const float inletX = group.front().position.x - 0.27f;
            const float halfSpread = 0.5f * lanePitch * static_cast<float>(group.size() - 1);
            for (std::size_t j = 0; j < group.size(); ++j) {
                const auto& port = group[j];
                const float laneY = sign * (sideStart + static_cast<float>(j) * lanePitch);
                const V3 a = port.position;
                const V3 b = a + port.direction * (opposed ? 0.10f : (vLayout ? 0.065f : 0.08f));
                const V3 d{std::max(inletX + 0.020f,
                                    a.x - 0.18f - 0.12f * std::abs(laneY - a.y)), laneY, laneZ};
                const V3 c = d + V3{opposed ? 0.09f : 0.105f, 0.0f, 0.0f};
                const V3 finish{inletX - 0.004f, laneY, laneZ};
                const auto bezier = [&](float t) {
                    const float u = 1.0f - t;
                    return a * (u * u * u) + b * (3.0f * u * u * t) +
                           c * (3.0f * u * t * t) + d * (t * t * t);
                };
                constexpr int headerSegments = 8;
                V3 previous = bezier(0.0f);
                for (int seg = 1; seg <= headerSegments; ++seg) {
                    const V3 next = bezier(static_cast<float>(seg) /
                                           static_cast<float>(headerSegments));
                    addCapsuleZone("header_bank_" + bankLabel + "_" + std::to_string(j) +
                                   "_" + std::to_string(seg - 1),
                                   VehicleFrameClearanceCategory::header,
                                   previous, next, headerRadius + 0.008f);
                    previous = next;
                }
                addCapsuleZone("header_bank_" + bankLabel + "_" + std::to_string(j) + "_lane",
                               VehicleFrameClearanceCategory::header,
                               previous, finish, headerRadius + 0.008f);
            }

            const float inletRadius = headerRadius + 0.006f;
            const float inletArea = static_cast<float>(pi) * inletRadius * inletRadius +
                                    4.0f * inletRadius * halfSpread;
            const float outletArea = static_cast<float>(pi) * tailRadius * tailRadius;
            const float collectorLength = std::clamp(
                static_cast<float>(info.collectorVolume) /
                    ((inletArea + outletArea) * 0.5f), 0.12f, 0.23f);
            const V3 collectorIn{inletX, sign * (sideStart + halfSpread), laneZ};
            const V3 collectorOut = collectorIn - V3{collectorLength, 0.0f, 0.0f};
            const float collectorHalfY = halfSpread + inletRadius + 0.004f;
            const float collectorHalfZ = inletRadius + 0.004f;
            addBoxZone("collector_bank_" + bankLabel, VehicleFrameClearanceCategory::exhaust,
                       {collectorOut.x - 0.012f, collectorIn.y - collectorHalfY, laneZ - collectorHalfZ},
                       {inletX + 0.022f, collectorIn.y + collectorHalfY, laneZ + collectorHalfZ});
            // Collector inlet flange ears (six per active collector).
            {
                const float span = std::max(0.020f, halfSpread);
                const float flangeX = inletX + 0.004f;
                const std::array<std::pair<float, float>, 6> tabs{{
                    {collectorIn.y + 0.70f * span, laneZ + inletRadius + 0.010f},
                    {collectorIn.y + 0.70f * span, laneZ - inletRadius - 0.010f},
                    {collectorIn.y - 0.70f * span, laneZ + inletRadius + 0.010f},
                    {collectorIn.y - 0.70f * span, laneZ - inletRadius - 0.010f},
                    {collectorIn.y + span + inletRadius + 0.009f, laneZ},
                    {collectorIn.y - span - inletRadius - 0.009f, laneZ}}};
                for (std::size_t tabIndex = 0; tabIndex < tabs.size(); ++tabIndex) {
                    const float ty = tabs[tabIndex].first;
                    const float tz = tabs[tabIndex].second;
                    addBoxZone("collector_ear_" + bankLabel + "_" + std::to_string(tabIndex),
                               VehicleFrameClearanceCategory::exhaust,
                               {flangeX - 0.009f, ty - 0.017f, tz - 0.017f},
                               {flangeX + 0.009f, ty + 0.017f, tz + 0.017f});
                }
            }

            const float mufflerLength = std::clamp(static_cast<float>(info.mufflerLength),
                0.0f, std::max(0.0f, collectorOut.x - end - 0.14f));
            const float start = end + mufflerLength;
            const V3 p3{start, sign * 0.27f, -0.19f};
            const V3 p1 = collectorOut + V3{-0.05f, 0.0f, 0.0f};
            const V3 p2{std::lerp(p1.x, p3.x, 0.65f), sign * 0.30f, -0.20f};
            const float tailMargin = tailRadius + 0.012f;
            addCapsuleZone("exhaust_tail_" + bankLabel + "_0",
                           VehicleFrameClearanceCategory::exhaust,
                           collectorOut, p1, tailMargin);
            addCapsuleZone("exhaust_tail_" + bankLabel + "_1",
                           VehicleFrameClearanceCategory::exhaust,
                           p1, p2, tailMargin);
            addCapsuleZone("exhaust_tail_" + bankLabel + "_2",
                           VehicleFrameClearanceCategory::exhaust,
                           p2, p3, tailMargin);
            const float tipRadius = static_cast<float>(info.tailDiameter * 0.5 / std::sqrt(2.0)) + 0.0015f;
            if (mufflerLength > 0.001f) {
                addCapsuleZone("exhaust_muffler_" + bankLabel,
                               VehicleFrameClearanceCategory::exhaust,
                               p3, {end, sign * 0.27f, -0.19f}, mufflerRadius + 0.010f);
            } else {
                addCapsuleZone("exhaust_muffler_" + bankLabel,
                               VehicleFrameClearanceCategory::exhaust,
                               p3, {end, sign * 0.27f, -0.19f}, tailMargin);
            }
            addCapsuleZone("exhaust_tip_" + bankLabel, VehicleFrameClearanceCategory::exhaust,
                           {end, sign * 0.27f, -0.19f},
                           {end - 0.15f, sign * 0.27f, -0.19f}, tipRadius + 0.010f);
            if (info.resonatorLength > 0.001) {
                const V3 resonatorDir = unit(V3{-0.70f, -sign * 0.55f, 0.45f});
                const V3 resonatorEnd = p2 + resonatorDir * static_cast<float>(info.resonatorLength);
                const float branchRadius =
                    static_cast<float>(info.resonatorDiameter * 0.5 + 0.0015);
                addCapsuleZone("exhaust_resonator_" + bankLabel,
                               VehicleFrameClearanceCategory::exhaust,
                               p2, resonatorEnd, branchRadius + 0.010f);
            }
        }
        // 3. Intake plenum, throttle necks, hoses and airboxes.
        const float plenumZ = engineOrigin.z + (opposed ? 0.23f : (deck + 0.12f));
        float minSt = 0.0f, maxSt = 0.0f;
        for (int i = 0; i < info.count && i < 16; ++i) {
            const float st = static_cast<float>(info.station[i]);
            if (i == 0) minSt = maxSt = st;
            else { minSt = std::min(minSt, st); maxSt = std::max(maxSt, st); }
        }
        const float lengthX = std::max(0.24f, maxSt - minSt + 0.16f);
        for (int plenum = 0; plenum < info.intakePlenums; ++plenum) {
            const float y = info.intakePlenums == 1 ? 0.0f : (plenum == 0 ? -0.051f : 0.051f);
            const float plenumWidth = info.intakePlenums == 1 ? 0.18f : 0.086f;
            addBoxZone("intake_plenum_" + std::to_string(plenum),
                       VehicleFrameClearanceCategory::intake,
                       {engineOrigin.x - lengthX * 0.5f - 0.012f,
                        y - plenumWidth * 0.5f - 0.012f, plenumZ - 0.050f},
                       {engineOrigin.x + lengthX * 0.5f + 0.070f,
                        y + plenumWidth * 0.5f + 0.012f, plenumZ + 0.050f});
        }
        const float airboxRadius = static_cast<float>(info.airboxDiameter * 0.5 + 0.0015);
        const float throatRadius = static_cast<float>(info.throttleDiameter * 0.5 + 0.0025);
        for (int branch = 0; branch < info.intakeBranches; ++branch) {
            const float sign = info.intakeBranches == 1 ? 1.0f : (branch == 0 ? -1.0f : 1.0f);
            const V3 throttle{engineOrigin.x + lengthX * 0.5f,
                              info.intakeBranches == 1 ? 0.0f : sign * 0.055f, plenumZ};
            const V3 hoseStart = throttle + V3{0.055f, 0.0f, 0.0f};
            const V3 boxPort{engineOrigin.x + lengthX * 0.5f + 0.14f, sign * 0.26f, plenumZ - 0.07f};
            addCapsuleZone("intake_throttle_neck_" + std::to_string(branch),
                           VehicleFrameClearanceCategory::intake,
                           throttle, hoseStart, throatRadius + 0.012f);
            addCapsuleZone("intake_hose_" + std::to_string(branch),
                           VehicleFrameClearanceCategory::intake,
                           hoseStart, boxPort, airboxRadius + 0.010f);
            const V3 boxEnd = boxPort + V3{0.0f, sign * 0.18f, 0.0f};
            const float boxMinY = std::min(boxPort.y, boxEnd.y) - 0.010f;
            const float boxMaxY = std::max(boxPort.y, boxEnd.y) + 0.010f;
            addBoxZone("intake_airbox_" + std::to_string(branch),
                       VehicleFrameClearanceCategory::intake,
                       {boxPort.x - 0.107f, boxMinY, boxPort.z - 0.062f},
                       {boxPort.x + 0.107f, boxMaxY, boxPort.z + 0.068f});
        }
    }

    // 4. Suspension coilover spring/damper capsules and arm sweeps.
    {
        const float staticWheelZ = wheelRadius - cgHeight;
        for (int i = 0; i < 4; ++i) {
            const float side = (i == 1 || i == 3) ? -1.0f : 1.0f;
            const float axle = i < 2 ? f : r;
            const float inboard = i < 2 ? 0.100f : 0.125f;
            const float innerY = side * p;
            const V3 wheelCenter{axle, side * halfTrack, staticWheelZ};
            const V3 lowerOuter = wheelCenter + V3{0.0f, -side * inboard, -0.105f};
            const V3 upperOuter = wheelCenter + V3{0.0f, -side * inboard, 0.105f};
            const V3 lowerFront{axle + 0.20f, innerY, -0.235f};
            const V3 lowerRear{axle - 0.20f, innerY, -0.235f};
            const V3 upperFront{axle + 0.16f, innerY, -0.04f};
            const V3 upperRear{axle - 0.16f, innerY, -0.04f};
            const V3 lowerMount = lowerOuter * 0.76f + (lowerFront + lowerRear) * 0.12f;
            const V3 topMount{axle, innerY, 0.115f};
            const V3 damper = topMount - lowerMount;
            const V3 topSeat = topMount - damper * 0.10f;
            const std::string corner = i == 0 ? "fl" : i == 1 ? "fr" : i == 2 ? "rl" : "rr";
            addCapsuleZone("coilover_" + corner, VehicleFrameClearanceCategory::suspension,
                           lowerMount, topSeat, 0.056f);
            const auto armZone = [&](const std::string& id, V3 pivot, V3 outer, float radius) {
                const V3 start = pivot + (outer - pivot) * 0.35f;
                addCapsuleZone(id, VehicleFrameClearanceCategory::suspension,
                               start, outer, radius);
            };
            armZone("lower_arm_front_" + corner, lowerFront, lowerOuter, 0.030f);
            armZone("lower_arm_rear_" + corner, lowerRear, lowerOuter, 0.030f);
            armZone("upper_arm_front_" + corner, upperFront, upperOuter, 0.024f);
            armZone("upper_arm_rear_" + corner, upperRear, upperOuter, 0.024f);
        }
    }
    return spec;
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
    const float sill = static_cast<float>(cfg.trackWidth) * 0.39f;
    const float toe = f - 0.60f;
    float forwardStation = 0.0f;
    for (int i = 0; i < info.count && i < 16; ++i)
        forwardStation = std::max(forwardStation, static_cast<float>(info.station[i]));
    const float firewall = std::max(r + 0.93f, engineOrigin.x + forwardStation + 0.37f);
    const SteeringLayout steering = makeSteeringLayout(cfg, info);
    const V3 steeringInnerNeutralFL{steering.rackX, steering.rackInnerY, steering.rackZ};
    const V3 steeringInnerNeutralFR{steering.rackX, -steering.rackInnerY, steering.rackZ};
    const V3 steeringWheelAxis = steering.upperAxis;
    const V3 steeringTopMarker = steering.wheelHub + steering.wheelUp * kSteeringWheelRadius;
    const V3 steeringPaddleBase = steering.wheelHub - steering.upperAxis * 0.030f -
                                  steering.wheelUp * 0.008f;
    const V3 steeringPaddleLeft = steeringPaddleBase - steering.wheelRight * 0.105f;
    const V3 steeringPaddleRight = steeringPaddleBase + steering.wheelRight * 0.105f;
    const V3 steeringBootLeft{steering.rackX, 0.287f, steering.rackZ};
    const V3 steeringBootRight{steering.rackX, -0.287f, steering.rackZ};
    const V3 steeringColumnTubeMid =
        steering.cabinJoint + steering.upperAxis * 0.085f;
    const V3 steeringColumnShroudMid =
        steering.cabinJoint + steering.upperAxis * 0.060f;

    add("frame_main", "", "aluminium", {0.0f, 0.0f, 0.0f});
    add("frame_front_cradle", "frame_main", "aluminium", {f, 0.0f, -0.235f});
    add("frame_rear_cradle", "frame_main", "aluminium", {r, 0.0f, -0.235f});
    add("bulkhead", "frame_main", "aluminium", {firewall, 0.0f, -0.10f});
    add("floor_pan", "frame_main", "aluminium", {(f + r) * 0.5f, 0.0f, -0.331f});
    add("frame_sill_left", "frame_main", "aluminium", {(firewall + toe) * 0.5f, sill, -0.26f});
    add("frame_sill_right", "frame_main", "aluminium", {(firewall + toe) * 0.5f, -sill, -0.26f});
    add("frame_sill_flange_left", "frame_sill_left", "aluminium",
        {(firewall + toe) * 0.5f, sill + 0.030f, -0.26f + 0.083f});
    add("frame_sill_flange_right", "frame_sill_right", "aluminium",
        {(firewall + toe) * 0.5f, -sill - 0.030f, -0.26f + 0.083f});
    add("frame_sill_bolt_rows", "frame_main", "steel",
        {(firewall + toe) * 0.5f, sill, -0.26f + 0.089f});
    add("frame_floor_tunnel", "frame_main", "aluminium",
        {(firewall + toe) * 0.5f, 0.0f, -0.20f});
    add("floor_underbody_left", "floor_pan", "aluminium",
        {(firewall + toe) * 0.5f, sill * 0.58f, -0.325f});
    add("floor_underbody_right", "floor_pan", "aluminium",
        {(firewall + toe) * 0.5f, -sill * 0.58f, -0.325f});
    add("floor_crossmember_front", "floor_pan", "aluminium", {toe, 0.0f, -0.26f});
    add("floor_crossmember_mid", "floor_pan", "aluminium",
        {0.5f * (toe + firewall), 0.0f, -0.26f});
    add("floor_crossmember_rear", "floor_pan", "aluminium", {firewall, 0.0f, -0.26f});
    // Phase 7A explicit node-graph structural frame components.
    {
        const float p = pivotY(cfg);
        const float frameTunnelY = std::max(0.12f, static_cast<float>(cfg.trackWidth) * 0.112f);
        const float frameRoofY = sill * 0.87f;
        const float frameRailZ = -0.235f;
        const float frameMidX = 0.5f * (toe + firewall);
        const float frameMountX = std::clamp(engineOrigin.x + 0.09f, r + 0.20f + 0.08f,
                                             firewall - 0.08f);
        const std::array<const char*, 2> frameSide{{"left", "right"}};
        const std::array<float, 2> frameSign{{1.0f, -1.0f}};
        for (int sideIndex = 0; sideIndex < 2; ++sideIndex) {
            const std::string s(frameSide[static_cast<std::size_t>(sideIndex)]);
            const float sign = frameSign[static_cast<std::size_t>(sideIndex)];
            add("frame_tunnel_" + s, "frame_main", "aluminium",
                {frameMidX, sign * frameTunnelY, -0.26f});
            add("frame_a_pillar_" + s, "frame_main", "aluminium",
                {(toe + (toe - 0.28f)) * 0.5f, sign * (sill + frameRoofY) * 0.5f, 0.025f});
            add("frame_c_pillar_" + s, "frame_main", "aluminium",
                {firewall, sign * (sill + frameRoofY) * 0.5f, 0.045f});
            add("frame_roof_rail_" + s, "frame_main", "aluminium",
                {0.5f * ((toe - 0.28f) + firewall), sign * frameRoofY, 0.33f});
            add("frame_front_sill_transition_" + s, "frame_front_cradle", "aluminium",
                {toe, sign * (sill + p) * 0.5f, -0.2475f});
            add("frame_front_bay_post_" + s, "frame_front_cradle", "aluminium",
                {toe, sign * p, -0.1375f});
            add("frame_rear_sill_transition_" + s, "frame_rear_cradle", "aluminium",
                {firewall, sign * (sill + p) * 0.5f, -0.2475f});
            add("frame_rear_bay_post_" + s, "frame_rear_cradle", "aluminium",
                {firewall, sign * p, -0.1375f});
            add("frame_front_rail_" + s, "frame_front_cradle", "aluminium",
                {(toe + f + 0.42f) * 0.5f, sign * p, frameRailZ});
            add("frame_front_upper_rail_" + s, "frame_front_cradle", "aluminium",
                {(toe + f + 0.16f) * 0.5f, sign * p, -0.04f});
            add("frame_front_crash_box_" + s, "frame_front_cradle", "aluminium",
                {f + 0.595f, sign * p, frameRailZ});
            add("frame_rear_rail_" + s, "frame_rear_cradle", "aluminium",
                {(firewall + r - 0.56f) * 0.5f, sign * p, frameRailZ});
            add("frame_rear_upper_rail_" + s, "frame_rear_cradle", "aluminium",
                {(firewall + r - 0.16f) * 0.5f, sign * p, -0.04f});
            add("frame_rear_engine_post_" + s, "frame_rear_cradle", "aluminium",
                {frameMountX, sign * p, -0.1375f});
            add("frame_engine_mount_arm_" + s, "frame_rear_cradle", "cast_aluminium",
                {frameMountX, sign * 0.28f, engineOrigin.z - 0.07f});
            add("frame_rear_crash_box_" + s, "frame_rear_cradle", "aluminium",
                {(r - 0.56f + r - 0.90f) * 0.5f, sign * p, -0.2725f});
        }
        add("frame_front_bumper_beam", "frame_front_cradle", "aluminium",
            {f + 0.77f, 0.0f, frameRailZ});
        add("frame_rear_bumper_beam", "frame_rear_cradle", "aluminium",
            {r - 0.90f, 0.0f, -0.325f});
        add("frame_front_cowl_cross", "frame_front_cradle", "aluminium",
            {toe, 0.0f, -0.04f});
        add("frame_rear_cowl_cross", "frame_rear_cradle", "aluminium",
            {firewall, 0.0f, -0.04f});
        add("frame_front_rack_cross", "frame_front_cradle", "cast_aluminium",
            {f + 0.20f, 0.0f, frameRailZ});
        add("frame_front_cooling_cross", "frame_front_cradle", "aluminium",
            {f + 0.42f, 0.0f, frameRailZ});
        add("frame_front_crash_cross", "frame_front_cradle", "aluminium",
            {f + 0.52f, 0.0f, frameRailZ});
        add("frame_roof_header_front", "frame_main", "aluminium",
            {toe - 0.28f, 0.0f, 0.31f});
        add("frame_roof_header_rear", "frame_main", "aluminium",
            {firewall, 0.0f, 0.35f});
        add("frame_dash_crossmember", "frame_main", "aluminium",
            {toe - 0.28f * (0.02f + 0.26f) / 0.57f, 0.0f, 0.02f});
        add("frame_firewall_header", "frame_main", "aluminium",
            {firewall, 0.0f, 0.215f});
    }
    add("bulkhead_firewall_plate", "bulkhead", "aluminium", {firewall, 0.0f, -0.13f});
    add("bulkhead_firewall_ports", "bulkhead", "bronze", {firewall, 0.0f, -0.12f});
    add("bulkhead_firewall_bolts", "bulkhead", "steel", {firewall, 0.0f, -0.05f});
    add("frame_strut_brace_front", "frame_main", "aluminium", {f + 0.085f, 0.0f, 0.172f});
    add("frame_strut_brace_rear", "frame_main", "aluminium", {r - 0.085f, 0.0f, 0.172f});
    add("frame_cross_brace_front", "frame_front_cradle", "cast_aluminium",
        {f - 0.20f, 0.0f, -0.235f});
    add("frame_cross_brace_rear", "frame_rear_cradle", "cast_aluminium",
        {r - 0.20f, 0.0f, -0.235f});
    add("frame_tow_point_front", "frame_front_cradle", "steel",
        {f + 0.77f + 0.10f, 0.30f, -0.235f});
    add("frame_tow_point_rear", "frame_rear_cradle", "steel",
        {r - 0.90f - 0.10f, -0.30f, -0.325f});
    // Phase 7B steering mechanism descriptors. The rack assembly root,
    // housing/tower/mounts, bulkhead pass-through grommet/bracket and cabin
    // column tube/shroud are chassis-fixed; the rack bar, pinion, shafts,
    // universal joints, wheel assembly/paddles, boots and tie rods animate.
    add("steering_rack", "frame_front_cradle", "steel",
        {steering.rackX, 0.0f, steering.rackZ});
    add("steering_rack_housing", "steering_rack", "cast_aluminium",
        {steering.rackX, 0.0f, steering.rackZ});
    add("steering_rack_mounts", "frame_front_rack_cross", "cast_aluminium",
        {steering.rackX, 0.0f, -0.207f});
    add("steering_pinion_tower", "steering_rack_housing", "cast_aluminium",
        {steering.pinionCenter.x, steering.pinionCenter.y, steering.rackZ + 0.012f});
    add("steering_rack_bar", "steering_rack", "steel",
        {steering.rackX, 0.0f, steering.rackZ}, true, {0.0f, 1.0f, 0.0f});
    add("steering_rack_end_rod_fl", "steering_rack", "steel",
        {steering.rackX, 0.30f, steering.rackZ}, true, {0.0f, 1.0f, 0.0f});
    add("steering_rack_end_rod_fr", "steering_rack", "steel",
        {steering.rackX, -0.30f, steering.rackZ}, true, {0.0f, 1.0f, 0.0f});
    add("steering_rack_inner_joint_fl", "steering_rack", "bronze",
        {steeringInnerNeutralFL.x, steeringInnerNeutralFL.y, steeringInnerNeutralFL.z}, true,
        {0.0f, 1.0f, 0.0f});
    add("steering_rack_inner_joint_fr", "steering_rack", "bronze",
        {steeringInnerNeutralFR.x, steeringInnerNeutralFR.y, steeringInnerNeutralFR.z}, true,
        {0.0f, 1.0f, 0.0f});
    add("steering_rack_boot_fl", "steering_rack", "rubber",
        {steeringBootLeft.x, steeringBootLeft.y, steeringBootLeft.z}, true, {0.0f, 1.0f, 0.0f});
    add("steering_rack_boot_fr", "steering_rack", "rubber",
        {steeringBootRight.x, steeringBootRight.y, steeringBootRight.z}, true, {0.0f, 1.0f, 0.0f});
    add("steering_rack_boot_clamp_fl", "steering_rack_boot_fl", "steel",
        {steeringBootLeft.x, steeringBootLeft.y, steeringBootLeft.z}, true, {0.0f, 1.0f, 0.0f});
    add("steering_rack_boot_clamp_fr", "steering_rack_boot_fr", "steel",
        {steeringBootRight.x, steeringBootRight.y, steeringBootRight.z}, true, {0.0f, 1.0f, 0.0f});
    add("steering_pinion", "steering_rack_housing", "steel",
        {steering.pinionCenter.x, steering.pinionCenter.y, steering.pinionCenter.z}, true,
        {steering.pinionAxis.x, steering.pinionAxis.y, steering.pinionAxis.z});
    add("steering_universal_joint_rack", "steering_pinion", "steel",
        {steering.lowerJoint.x, steering.lowerJoint.y, steering.lowerJoint.z}, true,
        {steering.pinionAxis.x, steering.pinionAxis.y, steering.pinionAxis.z});
    add("steering_intermediate_shaft", "steering_universal_joint_rack", "steel",
        {(steering.lowerJoint.x + steering.cabinJoint.x) * 0.5f,
         (steering.lowerJoint.y + steering.cabinJoint.y) * 0.5f,
         (steering.lowerJoint.z + steering.cabinJoint.z) * 0.5f}, true,
        {steering.intermediateAxis.x, steering.intermediateAxis.y, steering.intermediateAxis.z});
    add("steering_universal_joint_cabin", "steering_intermediate_shaft", "steel",
        {steering.cabinJoint.x, steering.cabinJoint.y, steering.cabinJoint.z}, true,
        {steering.upperAxis.x, steering.upperAxis.y, steering.upperAxis.z});
    add("steering_column_shaft", "steering_universal_joint_cabin", "steel",
        {(steering.cabinJoint.x + steering.wheelHub.x) * 0.5f,
         (steering.cabinJoint.y + steering.wheelHub.y) * 0.5f,
         (steering.cabinJoint.z + steering.wheelHub.z) * 0.5f}, true,
        {steering.upperAxis.x, steering.upperAxis.y, steering.upperAxis.z});
    add("steering_column_tube", "frame_dash_crossmember", "cast_aluminium",
        {steeringColumnTubeMid.x, steeringColumnTubeMid.y, steeringColumnTubeMid.z});
    add("steering_column_shroud", "steering_column_tube", "carbon_fibre",
        {steeringColumnShroudMid.x, steeringColumnShroudMid.y, steeringColumnShroudMid.z});
    add("steering_column_bearing_support", "frame_dash_crossmember", "cast_aluminium",
        {steering.supportBearing.x, steering.supportBearing.y, steering.supportBearing.z});
    add("steering_firewall_grommet", "frame_dash_crossmember", "rubber",
        {steering.grommetCenter.x, steering.grommetCenter.y, steering.grommetCenter.z});
    add("steering_firewall_bracket", "frame_dash_crossmember", "cast_aluminium",
        {steering.dashCrossX, steering.grommetCenter.y, steering.dashCrossTopZ});
    add("steering_wheel", "steering_column_shaft", "carbon_fibre",
        {steering.wheelHub.x, steering.wheelHub.y, steering.wheelHub.z}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("steering_wheel_rim", "steering_wheel", "carbon_fibre",
        {steering.wheelHub.x, steering.wheelHub.y, steering.wheelHub.z}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("steering_wheel_grips", "steering_wheel_rim", "rubber",
        {steering.wheelHub.x, steering.wheelHub.y, steering.wheelHub.z}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("steering_wheel_top_marker", "steering_wheel_rim", "bronze",
        {steeringTopMarker.x, steeringTopMarker.y, steeringTopMarker.z}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("steering_wheel_spokes", "steering_wheel", "aluminium",
        {steering.wheelHub.x, steering.wheelHub.y, steering.wheelHub.z}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("steering_wheel_hub", "steering_wheel", "cast_aluminium",
        {steering.wheelHub.x, steering.wheelHub.y, steering.wheelHub.z}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("steering_wheel_center_cap", "steering_wheel_hub", "chrome",
        {steering.wheelHub.x + steeringWheelAxis.x * 0.020f,
         steering.wheelHub.y + steeringWheelAxis.y * 0.020f,
         steering.wheelHub.z + steeringWheelAxis.z * 0.020f}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("steering_wheel_bolts", "steering_wheel_hub", "steel",
        {steering.wheelHub.x + steeringWheelAxis.x * 0.020f,
         steering.wheelHub.y + steeringWheelAxis.y * 0.020f,
         steering.wheelHub.z + steeringWheelAxis.z * 0.020f}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("steering_shift_paddle_left", "steering_wheel", "aluminium",
        {steeringPaddleLeft.x, steeringPaddleLeft.y, steeringPaddleLeft.z}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("steering_shift_paddle_right", "steering_wheel", "aluminium",
        {steeringPaddleRight.x, steeringPaddleRight.y, steeringPaddleRight.z}, true,
        {steeringWheelAxis.x, steeringWheelAxis.y, steeringWheelAxis.z});
    add("brake_line_junction", "frame_main", "cast_aluminium", {firewall + 0.02f, 0.0f, -0.29f});
    add("anti_roll_bar_front", "frame_main", "steel",
        {antiRollBarX(cfg, 0), 0.0f, kAntiRollBarZ}, true, {0.0f, 1.0f, 0.0f});
    add("anti_roll_bar_rear", "frame_main", "steel",
        {antiRollBarX(cfg, 1), 0.0f, kAntiRollBarZ}, true, {0.0f, 1.0f, 0.0f});
    add("anti_roll_bushing_front", "anti_roll_bar_front", "rubber",
        {antiRollBarX(cfg, 0), kAntiRollBushingY, kAntiRollBarZ});
    add("anti_roll_bushing_rear", "anti_roll_bar_rear", "rubber",
        {antiRollBarX(cfg, 1), kAntiRollBushingY, kAntiRollBarZ});
    add("anti_roll_bar_mount_front", "anti_roll_bar_front", "cast_aluminium",
        {antiRollBarX(cfg, 0), kAntiRollBushingY, -0.15f});
    add("anti_roll_bar_mount_rear", "anti_roll_bar_rear", "cast_aluminium",
        {antiRollBarX(cfg, 1), kAntiRollBushingY, -0.15f});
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
    // Driveline/transmission hardware descriptors.
    {
        const V3 bell = rearDiff + V3{0.20f, 0.0f, 0.04f};
        add("bellhousing_ribs", "transaxle_case", "cast_aluminium",
            {bell.x - 0.02f, 0.0f, bell.z});
        add("bellhousing_clutch_slave", "transaxle_case", "cast_aluminium",
            {bell.x - 0.02f, 0.152f, bell.z - 0.012f});
        add("transaxle_case_seam_bolts", "transaxle_case", "steel",
            {rearDiff.x - 0.25f, 0.0f, rearDiff.z + 0.035f});
        add("transaxle_case_end_cover", "transaxle_case", "cast_aluminium",
            {rearDiff.x - 0.377f, 0.0f, rearDiff.z + 0.035f});
        add("transaxle_cover_bolts", "transaxle_case_end_cover", "steel",
            {rearDiff.x - 0.388f, 0.0f, rearDiff.z + 0.035f});
        add("transaxle_fill_plug", "transaxle_case_end_cover", "bronze",
            {rearDiff.x - 0.393f, 0.038f, rearDiff.z + 0.108f});
        add("transaxle_drain_plug", "transaxle_case", "bronze",
            {rearDiff.x - 0.060f, -0.040f, rearDiff.z - 0.095f});
        add("transaxle_oil_filter", "transaxle_case", "cast_aluminium",
            {rearDiff.x - 0.080f, 0.185f, rearDiff.z - 0.035f});
        add("transaxle_oil_cooler_line", "transaxle_oil_filter", "rubber",
            {rearDiff.x - 0.060f, 0.160f, rearDiff.z + 0.020f});
        add("transaxle_lower_brace", "transaxle_case", "cast_aluminium",
            {rearDiff.x - 0.150f, 0.0f, -0.210f});
        if (info.layout != DriveLayout::rearWheelDrive) {
            add("front_differential_cover", "front_differential", "cast_aluminium",
                {frontDiff.x - 0.160f, 0.0f, frontDiff.z});
            add("front_differential_cover_bolts", "front_differential_cover", "steel",
                {frontDiff.x - 0.177f, 0.0f, frontDiff.z});
            add("front_differential_fill_plug", "front_differential", "bronze",
                {frontDiff.x - 0.025f, 0.028f, frontDiff.z + 0.086f});
        }
        if (info.layout != DriveLayout::frontWheelDrive) {
            add("rear_differential_cover", "rear_differential", "cast_aluminium",
                {rearDiff.x - 0.100f, 0.0f, rearDiff.z - 0.086f});
            add("rear_differential_cover_bolts", "rear_differential_cover", "steel",
                {rearDiff.x - 0.100f, 0.0f, rearDiff.z - 0.095f});
            add("rear_differential_drain_plug", "rear_differential_cover", "bronze",
                {rearDiff.x - 0.100f, 0.024f, rearDiff.z - 0.106f});
        }
        if (info.layout != DriveLayout::rearWheelDrive) {
            const V3 a = rearDiff + V3{0.08f, 0.16f, -0.08f};
            const V3 b{rearDiff.x + 0.88f, 0.16f, -0.20f};
            const V3 c{rearDiff.x + 1.12f, 0.0f, -0.20f};
            const V3 d = frontDiff + V3{-0.10f, 0.0f, -0.04f};
            add("propshaft_flange_rear", "propshaft", "steel",
                {a.x, a.y, a.z}, true, {1.0f, 0.0f, 0.0f});
            add("propshaft_flange_front", "propshaft", "steel",
                {d.x, d.y, d.z}, true, {1.0f, 0.0f, 0.0f});
            add("propshaft_ujoint_rear", "propshaft", "steel",
                {b.x, b.y, b.z}, true, {1.0f, 0.0f, 0.0f});
            add("propshaft_ujoint_front", "propshaft", "steel",
                {c.x, c.y, c.z}, true, {1.0f, 0.0f, 0.0f});
            add("propshaft_center_bearing", "propshaft", "rubber",
                {c.x, c.y, c.z}, true, {1.0f, 0.0f, 0.0f});
            add("propshaft_slip_joint", "propshaft", "steel",
                {0.5f * (b.x + c.x), 0.5f * (b.y + c.y), 0.5f * (b.z + c.z)}, true,
                {1.0f, 0.0f, 0.0f});
        }
    }

    const std::array<const char*, 4> corner{"fl", "fr", "rl", "rr"};
    const std::array<float, 4> axleX{f, f, r, r};
    const std::array<float, 4> sideY{halfTrack, -halfTrack, halfTrack, -halfTrack};
    for (int i = 0; i < 4; ++i) {
        const std::string c = corner[static_cast<std::size_t>(i)];
        const std::string cradle = std::string("frame_") +
            (i < 2 ? "front" : "rear") + "_cradle";
        const float axle = axleX[static_cast<std::size_t>(i)];
        const float side = sideY[static_cast<std::size_t>(i)];
        const bool leftSide = side > 0.0f;
        const std::array<float, 3> wheelPivot{axle, side, wheelRadius};
        const std::array<float, 3> coiloverPivot{axle, side * 0.58f, 0.115f};
        const std::array<float, 3> caliperPivot{axle, side, wheelRadius * 0.45f};
        const V3 brakeBody = brakeBodyAnchor(cfg, i);
        const bool driven = info.layout == DriveLayout::allWheelDrive
            || (info.layout == DriveLayout::frontWheelDrive && i < 2)
            || (info.layout == DriveLayout::rearWheelDrive && i >= 2);
        add("upright_" + c, cradle, "cast_aluminium", wheelPivot, false);
        add("wheel_" + c, "upright_" + c, "aluminium", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("tire_" + c, "wheel_" + c, "rubber", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("rotor_" + c, "upright_" + c, "steel", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("caliper_" + c, "upright_" + c, "ceramic_brake", caliperPivot);
        add("wishbone_upper_" + c, "frame_main", "steel", wheelPivot, true);
        add("wishbone_lower_" + c, "frame_main", "steel", wheelPivot, true);
        add("coilover_" + c, "frame_main", "aluminium", coiloverPivot, true);
        if (i < 2) {
            const float innerY = side > 0.0f ? steering.rackInnerY : -steering.rackInnerY;
            add("steering_link_" + c, "steering_rack", "steel",
                {steering.rackX, innerY, steering.rackZ}, true, {0.0f, 1.0f, 0.0f});
        } else {
            add("steering_link_" + c, "frame_rear_cradle", "steel",
                {axle - 0.11f, side > 0.0f ? 0.34f : -0.34f, -0.16f}, true,
                {0.0f, 1.0f, 0.0f});
        }
        if (driven) {
            add("halfshaft_" + c, i < 2 ? "front_differential" : "rear_differential", "steel",
                wheelPivot, true, {0.0f, 1.0f, 0.0f});
            add("cv_joint_inner_" + c, "halfshaft_" + c, "cast_aluminium", wheelPivot, true,
                {0.0f, 1.0f, 0.0f});
            add("cv_joint_outer_" + c, "halfshaft_" + c, "cast_aluminium", wheelPivot, true,
                {0.0f, 1.0f, 0.0f});
            add("cv_boot_inner_" + c, "halfshaft_" + c, "rubber", wheelPivot, true,
                {0.0f, 1.0f, 0.0f});
            add("cv_boot_outer_" + c, "halfshaft_" + c, "rubber", wheelPivot, true,
                {0.0f, 1.0f, 0.0f});
            add("cv_boot_clamp_inner_" + c, "halfshaft_" + c, "steel", wheelPivot, true,
                {0.0f, 1.0f, 0.0f});
            add("cv_boot_clamp_outer_" + c, "halfshaft_" + c, "steel", wheelPivot, true,
                {0.0f, 1.0f, 0.0f});
            add("cv_spline_" + c, "halfshaft_" + c, "steel", wheelPivot, true,
                {0.0f, 1.0f, 0.0f});
            add("cv_axle_nut_" + c, "halfshaft_" + c, "steel", wheelPivot, true,
                {0.0f, 1.0f, 0.0f});
        }
        add("frame_cradle_bracket_" + c, cradle, "cast_aluminium", {axle, side, -0.235f});
        add("frame_damper_tower_" + c, cradle, "cast_aluminium", coiloverPivot);
        add("frame_jack_point_" + c, leftSide ? "frame_sill_left" : "frame_sill_right", "steel",
            {i < 2 ? toe + 0.10f : firewall - 0.10f, leftSide ? sill : -sill, -0.295f});
        add("wishbone_pivot_upper_" + c, "wishbone_upper_" + c, "bronze",
            {axle, side * 0.58f, -0.040f}, true, {1.0f, 0.0f, 0.0f});
        add("wishbone_pivot_lower_" + c, "wishbone_lower_" + c, "bronze",
            {axle, side * 0.58f, -0.235f}, true, {1.0f, 0.0f, 0.0f});
        add("wishbone_ball_joint_upper_" + c, "wishbone_upper_" + c, "steel", wheelPivot, true);
        add("wishbone_ball_joint_lower_" + c, "wishbone_lower_" + c, "steel", wheelPivot, true);
        add("upright_hub_carrier_" + c, "upright_" + c, "cast_aluminium", wheelPivot);
        add("hub_bearing_cap_" + c, "upright_" + c, "steel", wheelPivot);
        add("abs_sensor_" + c, "upright_" + c, "bronze", wheelPivot, true);
        add("abs_sensor_cable_" + c, "upright_" + c, "rubber", wheelPivot, true);
        add("coilover_body_" + c, "coilover_" + c, "aluminium", coiloverPivot, true);
        add("coilover_collar_" + c, "coilover_" + c, "bronze", coiloverPivot, true);
        add("coilover_spring_seat_" + c, "coilover_" + c, "aluminium", coiloverPivot, true);
        add("coilover_bump_stop_" + c, "coilover_" + c, "rubber", coiloverPivot, true);
        add("coilover_top_mount_" + c, "coilover_" + c, "rubber", coiloverPivot, true);
        add("steering_tie_rod_end_" + c, "steering_link_" + c, "bronze", wheelPivot, true,
            {0.0f, 0.0f, 1.0f});
        add("steering_tie_rod_adjuster_" + c, "steering_link_" + c, "steel", wheelPivot, true,
            {0.0f, 1.0f, 0.0f});
        add("anti_roll_drop_link_" + c,
            i < 2 ? "anti_roll_bar_front" : "anti_roll_bar_rear", "steel",
            {axle, side, -0.16f}, true, {1.0f, 0.0f, 0.0f});
        add("brake_line_" + c, "frame_main", "steel",
            {brakeBody.x, brakeBody.y, brakeBody.z});
        add("brake_hose_" + c, "caliper_" + c, "rubber", caliperPivot, true);
        add("caliper_pads_" + c, "caliper_" + c, "cast_iron", caliperPivot);
        add("caliper_bolts_" + c, "caliper_" + c, "steel", caliperPivot);
        add("caliper_bleed_" + c, "caliper_" + c, "bronze", caliperPivot);
        add("rotor_hat_" + c, "rotor_" + c, "cast_iron", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("rotor_retaining_screws_" + c, "rotor_" + c, "steel", wheelPivot, true,
            {0.0f, 1.0f, 0.0f});
        add("wheel_hub_" + c, "wheel_" + c, "cast_iron", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("wheel_lug_nuts_" + c, "wheel_" + c, "steel", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("wheel_center_cap_" + c, "wheel_" + c, "chrome", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("wheel_rim_lip_" + c, "wheel_" + c, "aluminium", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("wheel_spoke_" + c, "wheel_" + c, "aluminium", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("wheel_spoke_bolts_" + c, "wheel_" + c, "steel", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("wheel_studs_" + c, "wheel_" + c, "steel", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("wheel_valve_" + c, "wheel_" + c, "rubber", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("rotor_vented_disc_" + c, "rotor_" + c, "steel", wheelPivot, true, {0.0f, 1.0f, 0.0f});
        add("rotor_drilled_" + c, "rotor_" + c, "carbon_fibre", wheelPivot, true,
            {0.0f, 1.0f, 0.0f});
        add("caliper_retainer_pins_" + c, "caliper_" + c, "steel", caliperPivot);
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
    std::array<bool, 2> activeBank{false, false};
    for (int i = 0; i < info.count && i < 16; ++i) {
        const int bank = std::clamp(info.cylinderBank[i], 0, 1);
        activeBank[static_cast<std::size_t>(bank)] = true;
    }
    if (info.count > 0) {
        const EngineVisualLayout L = engineVisualLayout(cfg, info);
        add("engine_crankcase", "engine_block", "cast_aluminium",
            {L.origin.x, L.origin.y, L.origin.z});
        add("engine_oil_pan", "engine_crankcase", "cast_aluminium",
            {L.origin.x, 0.0f, L.origin.z - 0.125f});
        add("engine_oil_drain_plug", "engine_oil_pan", "bronze",
            {L.x0 + 0.040f, -0.045f, L.origin.z - 0.154f});
        add("engine_dipstick", "engine_crankcase", "steel",
            {L.x0 + 0.060f, -0.066f, L.origin.z - 0.020f});
        const int mainCapCount = info.count + 1;
        for (int k = 0; k < mainCapCount; ++k) {
            const float t = mainCapCount > 1
                ? static_cast<float>(k) / static_cast<float>(mainCapCount - 1) : 0.0f;
            const float x = std::lerp(L.x0 + 0.030f, L.x1 - 0.030f, t);
            add("engine_main_cap_" + std::to_string(k), "engine_crankcase", "cast_iron",
                {x, 0.0f, L.origin.z - 0.060f});
        }
        for (int bank = 0; bank < 2; ++bank) {
            if (!activeBank[static_cast<std::size_t>(bank)]) continue;
            int first = -1, last = -1;
            for (int i = 0; i < info.count && i < 16; ++i) {
                if (info.cylinderBank[i] != bank) continue;
                if (first < 0 || info.station[i] < info.station[first]) first = i;
                if (last < 0 || info.station[i] > info.station[last]) last = i;
            }
            if (first < 0) continue;
            const float rot = static_cast<float>(L.inlineLayout ? 0.0 : info.bankAngleCyl[first]);
            const float sign = bank == 0 ? -1.0f : 1.0f;
            const V3 axis{0.0f, std::sin(rot), std::cos(rot)};
            const V3 side{0.0f, std::cos(rot), -std::sin(rot)};
            const V3 outward = side * sign;
            const float midStation = static_cast<float>(
                0.5 * (info.station[first] + info.station[last]));
            const V3 rail = V3{engineOrigin.x + midStation, 0.0f, engineOrigin.z}
                + axis * (L.deck + 0.055f) - outward * (L.bore * 0.90f);
            add("engine_fuel_rail_" + std::to_string(bank), "engine_block", "steel",
                {rail.x, rail.y, rail.z});
        }
        for (int p = 0; p < info.intakePlenums; ++p) {
            const float y = info.intakePlenums == 1 ? 0.0f : (p == 0 ? -0.051f : 0.051f);
            add("engine_intake_plenum_" + std::to_string(p), "engine_block", "carbon_fibre",
                {engineOrigin.x, y, L.plenumZ});
        }
        for (int branch = 0; branch < info.intakeBranches; ++branch) {
            const float sign = info.intakeBranches == 1 ? 1.0f : (branch == 0 ? -1.0f : 1.0f);
            const V3 throttle{engineOrigin.x + L.lengthX * 0.5f,
                              info.intakeBranches == 1 ? 0.0f : sign * 0.055f, L.plenumZ};
            const int plenumIndex = std::min(branch, std::max(0, info.intakePlenums - 1));
            add("engine_throttle_body_" + std::to_string(branch),
                "engine_intake_plenum_" + std::to_string(plenumIndex), "aluminium",
                {throttle.x + 0.0275f, throttle.y, throttle.z});
            add("engine_throttle_plate_" + std::to_string(branch),
                "engine_throttle_body_" + std::to_string(branch), "bronze",
                {throttle.x + 0.0275f, throttle.y, throttle.z}, true, {0.0f, 1.0f, 0.0f});
            add("engine_airbox_" + std::to_string(branch),
                "engine_throttle_body_" + std::to_string(branch), "carbon_fibre",
                {engineOrigin.x + L.lengthX * 0.5f + 0.14f, sign * 0.35f, L.plenumZ - 0.07f});
        }
        add("engine_alternator", "engine_block", "cast_aluminium",
            {L.alternatorBody.x, L.alternatorBody.y, L.alternatorBody.z});
        add("engine_pulley_alternator", "engine_alternator", "aluminium",
            {L.alternatorPulley.x, L.alternatorPulley.y, L.alternatorPulley.z}, true,
            {1.0f, 0.0f, 0.0f});
        add("engine_water_pump", "engine_block", "cast_aluminium",
            {L.waterPumpBody.x, L.waterPumpBody.y, L.waterPumpBody.z});
        add("engine_pulley_water_pump", "engine_water_pump", "aluminium",
            {L.waterPumpPulley.x, L.waterPumpPulley.y, L.waterPumpPulley.z}, true,
            {1.0f, 0.0f, 0.0f});
        add("engine_pulley_crank", "engine_crank", "aluminium",
            {L.crankPulley.x, L.crankPulley.y, L.crankPulley.z}, true,
            {1.0f, 0.0f, 0.0f});
        add("engine_drive_belt", "engine_pulley_crank", "rubber",
            {L.pulleyX + 0.002f, -0.04f, L.origin.z + 0.06f});
        add("engine_starter", "engine_block", "cast_aluminium",
            {L.starterBody.x, L.starterBody.y, L.starterBody.z});
        add("engine_accessory_bracket", "engine_block", "cast_aluminium",
            {L.x1 - 0.010f, -0.050f, L.origin.z + 0.015f});
        add("engine_flywheel_ring", "engine_flywheel", "steel",
            {engineOrigin.x + L.minStation - 0.083f, 0.0f, engineOrigin.z}, true,
            {1.0f, 0.0f, 0.0f});
        add("bellhousing_bolt_circle", "transaxle_case", "steel",
            {rearDiff.x + 0.262f, 0.0f, rearDiff.z + 0.04f});

        float forwardStation = 0.0f;
        for (int i = 0; i < info.count && i < 16; ++i)
            forwardStation = std::max(forwardStation, static_cast<float>(info.station[i]));
        const float firewall = std::max(r + 0.93f,
                                        engineOrigin.x + forwardStation + 0.37f);
        const float mountX = std::clamp(engineOrigin.x + 0.09f, r + 0.20f, firewall);
        for (float sign : {-1.0f, 1.0f}) {
            add(sign > 0.0f ? "engine_mount_left" : "engine_mount_right", "frame_rear_cradle",
                "rubber", {mountX, sign * 0.095f, engineOrigin.z - 0.0775f});
            add(sign > 0.0f ? "transaxle_mount_left" : "transaxle_mount_right",
                "frame_rear_cradle", "rubber", {r - 0.20f, sign * 0.13f, -0.2025f});
        }
        for (int i = 0; i < info.count && i < 16; ++i) {
            const float rot = static_cast<float>(info.bankAngleCyl[i]);
            const int bank = std::clamp(info.cylinderBank[i], 0, 1);
            const float sign = bank == 0 ? -1.0f : 1.0f;
            const V3 axis{0.0f, std::sin(rot), std::cos(rot)};
            const V3 side{0.0f, std::cos(rot), -std::sin(rot)};
            const V3 outward = side * sign;
            const V3 base{engineOrigin.x + static_cast<float>(info.station[i]),
                          engineOrigin.y, engineOrigin.z};
            const V3 head = base + axis * (L.deck + 0.022f);
            const V3 port = head + outward * (L.bore * 0.68f);
            const std::string suffix = std::to_string(i);
            add("engine_head_" + suffix, "engine_block", "cast_aluminium",
                {head.x, head.y, head.z});
            add("engine_valve_cover_" + suffix, "engine_head_" + suffix, "aluminium",
                {base.x, base.y + axis.y * (L.deck + 0.070f),
                 base.z + axis.z * (L.deck + 0.070f)});
            add("exhaust_flange_" + suffix, "exhaust_header_" + suffix, "stainless_exhaust",
                {port.x, port.y, port.z});
            add("exhaust_primary_collar_" + suffix, "exhaust_header_" + suffix,
                "stainless_exhaust", {port.x - 0.25f, port.y, port.z});
            add("exhaust_primary_wrap_" + suffix, "exhaust_header_" + suffix, "heat_wrap",
                {port.x - 0.24f, port.y, port.z});
            add("engine_fuel_injector_" + suffix,
                "engine_fuel_rail_" + std::to_string(bank), "steel",
                {head.x, head.y, head.z});
        }
    }
    for (int bank = 0; bank < tailBankCount; ++bank) {
        const std::string suffix = std::to_string(bank);
        const float sign = bank == 0 ? -1.0f : 1.0f;
        add("exhaust_collector_" + suffix, "engine_block", "stainless_exhaust",
            {engineOrigin.x - 0.38f, sign * 0.16f, -0.20f});
        add("exhaust_collector_flange_" + suffix, "exhaust_collector_" + suffix,
            "cast_aluminium", {engineOrigin.x - 0.58f, sign * 0.18f, -0.20f});
        add("exhaust_collector_hanger_" + suffix, "exhaust_collector_" + suffix, "rubber",
            {r - 0.32f, sign * 0.438f, -0.23f});
        add("exhaust_collector_wrap_" + suffix, "exhaust_collector_" + suffix, "heat_wrap",
            {engineOrigin.x - 0.56f, sign * 0.18f, -0.20f});
        add("exhaust_o2_bung_" + suffix, "exhaust_collector_" + suffix, "bronze",
            {engineOrigin.x - 0.58f, sign * 0.22f, -0.19f});
        add("exhaust_o2_cable_" + suffix, "exhaust_o2_bung_" + suffix, "rubber",
            {engineOrigin.x - 0.62f, sign * 0.31f, -0.10f});
        add("exhaust_resonator_" + suffix, "exhaust_collector_" + suffix, "heat_wrap",
            {engineOrigin.x - 0.64f, sign * 0.25f, -0.16f});
        add("exhaust_resonator_clamp_" + suffix, "exhaust_resonator_" + suffix, "steel",
            {engineOrigin.x - 0.64f, sign * 0.25f, -0.16f});
        add("exhaust_muffler_" + suffix, "exhaust_collector_" + suffix, "stainless_exhaust",
            {r - 0.62f, sign * 0.27f, -0.19f});
        add("exhaust_muffler_hanger_" + suffix, "exhaust_muffler_" + suffix, "rubber",
            {r - 0.62f, sign * 0.45f, -0.23f});
        add("exhaust_tailpipe_" + suffix, "exhaust_muffler_" + suffix, "stainless_exhaust",
            {r - 0.95f, sign * 0.27f, -0.19f});
        add("exhaust_tip_rolled_" + suffix, "exhaust_tailpipe_" + suffix, "chrome",
            {r - 1.02f, sign * 0.27f, -0.19f});
        add("exhaust_tail_valve_" + suffix + "_0", "exhaust_tailpipe_" + suffix, "steel",
            {r - 1.02f, sign * 0.27f - 0.012f, -0.19f}, true, {0.0f, 0.0f, 1.0f});
        add("exhaust_tail_valve_" + suffix + "_1", "exhaust_tailpipe_" + suffix, "steel",
            {r - 1.02f, sign * 0.27f + 0.012f, -0.19f}, true, {0.0f, 0.0f, 1.0f});
        add("exhaust_clamp_" + suffix, "exhaust_collector_" + suffix, "steel",
            {engineOrigin.x - 0.38f, sign * 0.16f, -0.20f});
        add("exhaust_muffler_clamp_" + suffix, "exhaust_muffler_" + suffix, "steel",
            {r - 0.62f, sign * 0.27f, -0.19f});
        add("exhaust_tail_clamp_" + suffix, "exhaust_tailpipe_" + suffix, "steel",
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
        // --- Phase 7A node-graph structural frame/chassis (visual only) ---
        {
            const Color alloy = palette("aluminium");
            const Color cast = palette("cast_aluminium");
            const Color floorColor = palette("cast_iron");
            const Color bolt = palette("steel");
            const Color machined = palette("aluminium");
            const Color bronze = palette("bronze");
            const Color rubber = palette("rubber");
            const Color dark = palette("carbon_fibre");
            const Color hose = palette("rubber");
            const float f = static_cast<float>(cfg.cgToFront);
            const float r = -static_cast<float>(cfg.cgToRear);
            const float track = static_cast<float>(cfg.trackWidth);
            const float halfTrack = track * 0.5f;
            const float p = pivotY(cfg);
            const float sill = track * 0.39f;
            const float sillZ = -0.26f;
            const float cradleZ = -0.235f;
            const float railZ = cradleZ;
            const float toe = f - 0.60f;
            float forwardStation = 0.0f;
            for (int i = 0; i < info.count && i < 16; ++i)
                forwardStation = std::max(forwardStation, static_cast<float>(info.station[i]));
            const float firewall = std::max(r + 0.93f, engineOrigin.x + forwardStation + 0.37f);
            const float cabinMidX = 0.5f * (toe + firewall);
            const float tunnelY = std::max(0.12f, track * 0.112f);
            const float roofY = sill * 0.87f;
            const float frontCrashRootX = f + 0.42f;
            const float frontCrashMidX = f + 0.52f;
            const float frontBumperX = f + 0.77f;
            const float rearBumperX = r - 0.90f;
            const float rearCrashZ = -0.325f;
            const float mountX = std::clamp(engineOrigin.x + 0.09f, r + 0.20f + 0.08f,
                                            firewall - 0.08f);

            const VehicleFrameSpec spec = vehicleFrameSpec(cfg, info);
            const auto beamAxes = [](V3 axisIn, V3& lateral, V3& vertical) {
                const V3 axis = unit(axisIn);
                lateral = unit(cross(std::abs(axis.z) > 0.92f ? V3{0, 1, 0} : V3{0, 0, 1}, axis));
                vertical = cross(axis, lateral);
            };
            const auto nodePosition = [&](const std::string& id) {
                for (const auto& node : spec.nodes)
                    if (node.id == id) return node.position;
                throw std::runtime_error("frame node not found: " + id);
            };
            (void)nodePosition;

            // 1. All structural members are built literally from the declared nodes.
            for (const auto& member : spec.members) {
                const Color color = palette(member.material);
                if (member.shape == VehicleFrameMemberShape::tube) {
                    const float tubeRadius = member.width * 0.5f;
                    carOpaque.cylinder(member.start, member.end, tubeRadius, tubeRadius,
                                       lod.scaledSegments(12, 6), color, true);
                } else {
                    carOpaque.beam(member.start, member.end, member.width, member.height,
                                   member.bevel, color);
                }
                if (member.role == VehicleFrameMemberRole::crashBox) {
                    V3 lateral, vertical;
                    const V3 axis = unit(member.end - member.start);
                    beamAxes(axis, lateral, vertical);
                    const M4 rot = orientedBasis(axis, lateral, vertical);
                    const int bands = lod.scaledCount(3, 1);
                    for (int band = 0; band < bands; ++band) {
                        const float t = (static_cast<float>(band) + 0.5f) /
                                        static_cast<float>(bands);
                        const V3 center = member.start + (member.end - member.start) * t;
                        carOpaque.box(center, {0.011f, member.width * 0.5f + 0.0045f,
                                               member.height * 0.5f + 0.0045f},
                                      cast, rot);
                    }
                }
            }

            // 2. Node joint treatments: cast sleeves/bolted collars, gussets, end caps,
            // clevis pickups, tower crowns and strut-brace adjusters.
            std::vector<std::vector<int>> incident(spec.nodes.size());
            for (int mi = 0; mi < static_cast<int>(spec.members.size()); ++mi) {
                const auto& member = spec.members[static_cast<std::size_t>(mi)];
                incident[static_cast<std::size_t>(member.nodeA)].push_back(mi);
                incident[static_cast<std::size_t>(member.nodeB)].push_back(mi);
            }
            const auto otherEndpoint = [&](const VehicleFrameMember& m, int nodeIndex) {
                return m.nodeA == nodeIndex ? m.end : m.start;
            };
            const auto primaryIncident = [&](int nodeIndex,
                                             std::initializer_list<VehicleFrameMemberRole> roles)
                -> const VehicleFrameMember* {
                const auto& list = incident[static_cast<std::size_t>(nodeIndex)];
                for (auto role : roles) {
                    for (int mi : list) {
                        const auto& m = spec.members[static_cast<std::size_t>(mi)];
                        if (m.role == role) return &m;
                    }
                }
                return list.empty() ? nullptr : &spec.members[static_cast<std::size_t>(list.front())];
            };
            for (int ni = 0; ni < static_cast<int>(spec.nodes.size()); ++ni) {
                const auto& node = spec.nodes[static_cast<std::size_t>(ni)];
                const unsigned flags = node.jointFlags;
                const V3 pos = node.position;
                const auto& list = incident[static_cast<std::size_t>(ni)];
                if (list.empty()) continue;

                if (flags & frameJoint(VehicleFrameJointFlag::endCap)) {
                    const auto& m = spec.members[static_cast<std::size_t>(list.front())];
                    const V3 outward = unit(pos - otherEndpoint(m, ni));
                    carOpaque.beam(pos - outward * 0.010f, pos + outward * 0.016f,
                                   m.width + 0.024f, m.height + 0.024f, m.bevel + 0.006f, cast);
                    addBolt(carOpaque, pos + outward * 0.016f, outward, 0.010f, 0.008f,
                            bolt, lod, machined);
                }

                if (flags & (frameJoint(VehicleFrameJointFlag::boltedFlange) |
                             frameJoint(VehicleFrameJointFlag::mountBracket))) {
                    const VehicleFrameMember* m = nullptr;
                    if (list.size() >= 2 || (flags & frameJoint(VehicleFrameJointFlag::boltedFlange))) {
                        m = primaryIncident(ni, {VehicleFrameMemberRole::crashBox,
                                                 VehicleFrameMemberRole::mainRail,
                                                 VehicleFrameMemberRole::crossMember,
                                                 VehicleFrameMemberRole::bumperBeam});
                    }
                    if (m) {
                        V3 lateral, vertical;
                        const V3 axis = unit(m->end - m->start);
                        beamAxes(axis, lateral, vertical);
                        const M4 rot = orientedBasis(axis, lateral, vertical);
                        const bool flange = (flags & frameJoint(VehicleFrameJointFlag::boltedFlange)) != 0u;
                        const float sleeveHalf = flange ? 0.030f : 0.040f;
                        const float extra = flange ? 0.012f : 0.011f;
                        carOpaque.box(pos, {sleeveHalf, m->width * 0.5f + extra,
                                            m->height * 0.5f + extra}, cast, rot);
                        const V3 topDir = vertical;
                        const float topSurface = m->height * 0.5f + extra;
                        for (float da : {-0.014f, 0.014f}) {
                            for (float dl : {-0.015f, 0.015f}) {
                                addBolt(carOpaque,
                                        pos + topDir * topSurface + axis * da + lateral * dl,
                                        topDir, 0.0068f, 0.0060f, bolt, lod, machined);
                            }
                        }
                        for (float side : {-1.0f, 1.0f}) {
                            const V3 sideDir = lateral * side;
                            addBolt(carOpaque, pos + sideDir * (m->width * 0.5f + extra),
                                    sideDir, 0.0065f, 0.0060f, bolt, lod, machined);
                        }
                    }
                }

                if (flags & frameJoint(VehicleFrameJointFlag::pickupClevis)) {
                    const VehicleFrameMember* m = primaryIncident(ni, {
                        VehicleFrameMemberRole::mainRail, VehicleFrameMemberRole::crossMember});
                    if (m) {
                        V3 lateral, vertical;
                        const V3 axis = unit(m->end - m->start);
                        beamAxes(axis, lateral, vertical);
                        const M4 rot = orientedBasis(axis, lateral, vertical);
                        carOpaque.box(pos, {0.032f, m->width * 0.5f + 0.010f,
                                            m->height * 0.5f + 0.010f}, cast, rot);
                    }
                    const float sideSign = pos.y >= 0.0f ? 1.0f : -1.0f;
                    for (float dx : {-0.034f, 0.034f}) {
                        carOpaque.box(pos + V3{dx, sideSign * 0.032f, 0.0f},
                                      {0.006f, 0.030f, 0.032f}, cast);
                    }
                    carOpaque.cylinder(pos - V3{0.044f, 0.0f, 0.0f},
                                       pos + V3{0.044f, 0.0f, 0.0f},
                                       0.010f, 0.010f, lod.scaledSegments(12, 6), bolt);
                    addBolt(carOpaque, pos + V3{0.044f, 0.0f, 0.0f}, V3{1, 0, 0},
                            0.0115f, 0.0085f, bolt, lod, machined);
                    addBolt(carOpaque, pos - V3{0.044f, 0.0f, 0.0f}, V3{-1, 0, 0},
                            0.0115f, 0.0085f, bolt, lod, machined);
                }

                if (flags & frameJoint(VehicleFrameJointFlag::gusset)) {
                    const int maxGussets =
                        (flags & frameJoint(VehicleFrameJointFlag::towerCrown)) ? 3 : 4;
                    struct Direction {
                        V3 dir;
                        float length;
                    };
                    std::vector<Direction> dirs;
                    for (int mi : list) {
                        const auto& m = spec.members[static_cast<std::size_t>(mi)];
                        const V3 delta = otherEndpoint(m, ni) - pos;
                        const float len = length(delta);
                        if (len > 0.055f) dirs.push_back({delta * (1.0f / len), len});
                    }
                    struct Pair {
                        int i, j;
                        float score;
                    };
                    std::vector<Pair> pairs;
                    for (int i = 0; i < static_cast<int>(dirs.size()); ++i)
                        for (int j = i + 1; j < static_cast<int>(dirs.size()); ++j) {
                            const float dotv = dot(dirs[static_cast<std::size_t>(i)].dir,
                                                   dirs[static_cast<std::size_t>(j)].dir);
                            const float crossLen = length(cross(dirs[static_cast<std::size_t>(i)].dir,
                                                                dirs[static_cast<std::size_t>(j)].dir));
                            if (crossLen > 0.38f && dotv < 0.78f && dotv > -0.88f)
                                pairs.push_back({i, j, crossLen});
                        }
                    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) {
                        return a.score > b.score;
                    });
                    if (static_cast<int>(pairs.size()) > maxGussets) pairs.resize(maxGussets);
                    for (const Pair& pair : pairs) {
                        const auto& da = dirs[static_cast<std::size_t>(pair.i)];
                        const auto& db = dirs[static_cast<std::size_t>(pair.j)];
                        const float legA = std::min(0.085f, 0.34f * da.length);
                        const float legB = std::min(0.085f, 0.34f * db.length);
                        addGusset(carOpaque, pos, da.dir * legA, db.dir * legB, 0.008f, cast);
                    }
                }
            }

            // 3. Shock tower caps around the physical coilover top mounts and
            // strut-brace adjuster collars on the transverse tower braces.
            for (int axleIndex = 0; axleIndex < 2; ++axleIndex) {
                const float axle = axleIndex == 0 ? f : r;
                for (float sign : {-1.0f, 1.0f}) {
                    const V3 topMount{axle, sign * p, 0.115f};
                    carOpaque.box(topMount + V3{0.0f, 0.0f, 0.015f},
                                  {0.056f, 0.040f, 0.007f}, cast);
                    addRing(carOpaque, topMount + V3{0.0f, 0.0f, 0.011f}, V3{0, 0, 1},
                            0.030f, 0.062f, 0.008f, lod.scaledSegments(20, 10), cast);
                    addRing(carOpaque, topMount + V3{0.0f, 0.0f, 0.006f}, V3{0, 0, 1},
                            0.024f, 0.042f, 0.006f, lod.scaledSegments(18, 9), machined);
                    addBoltCircle(carOpaque, topMount + V3{0.0f, 0.0f, 0.022f}, V3{0, 0, 1},
                                  0.048f, 4, 0.0072f, 0.0065f, bolt, machined, lod, 0.785398f);
                }
            }
            for (const auto& member : spec.members) {
                if (member.partId != "frame_strut_brace_front" &&
                    member.partId != "frame_strut_brace_rear") continue;
                const V3 axis = unit(member.end - member.start);
                const V3 center = (member.start + member.end) * 0.5f;
                const float braceRadius = member.width * 0.5f;
                addWeldCollar(carOpaque, center - axis * 0.050f, axis, braceRadius,
                              0.020f, cast, lod, 16);
                addRing(carOpaque, center, axis, braceRadius + 0.001f, braceRadius + 0.015f,
                        0.064f, lod.scaledSegments(18, 10), cast);
                addWeldCollar(carOpaque, center + axis * 0.050f, axis, braceRadius,
                              0.020f, cast, lod, 16);
                addBolt(carOpaque, center + V3{0.0f, 0.0f, braceRadius + 0.015f}, V3{0, 0, 1},
                        0.0065f, 0.0055f, bolt, lod, machined);
            }

            // 4. Rear toe-link bracket tying the rear steering pivot to the rear
            // lower crossmember.
            for (float sign : {-1.0f, 1.0f}) {
                const V3 rearLink{r - 0.11f, sign * 0.34f, -0.16f};
                const V3 rearCross{r - 0.20f, sign * 0.34f, cradleZ};
                carOpaque.beam(rearLink, rearCross, 0.045f, 0.050f, 0.008f, cast);
                addGusset(carOpaque, rearCross, rearLink - rearCross, V3{0, 0, -0.080f},
                          0.010f, cast);
                addBolt(carOpaque, {rearCross.x, rearCross.y, rearCross.z + 0.036f}, V3{0, 0, 1},
                        0.009f, 0.008f, bolt, lod, machined);
            }

            // 5. Sill extrusion details: flange seams, outer seam ribs, mounting
            // brackets, LOD bolt rows and reinforced jacking pads.
            for (float sign : {-1.0f, 1.0f}) {
                const float y = sign * sill;
                for (float zOffset : {0.080f, -0.080f}) {
                    carOpaque.beam({toe - 0.008f, y, sillZ + zOffset},
                                   {firewall + 0.008f, y, sillZ + zOffset},
                                   0.146f, 0.010f, 0.0025f, alloy);
                }
                carOpaque.beam({toe + 0.020f, y + sign * 0.064f, sillZ},
                               {firewall - 0.020f, y + sign * 0.064f, sillZ},
                               0.012f, 0.028f, 0.004f, cast);
                for (float dy : {-0.042f, 0.042f})
                    addBoltRow(carOpaque, {toe + 0.045f, y + dy, sillZ + 0.086f},
                               {firewall - 0.045f, y + dy, sillZ + 0.086f}, V3{0, 0, 1},
                               8, 0.0068f, 0.0062f, bolt, machined, lod);
                for (float x : {toe + 0.16f, cabinMidX, firewall - 0.16f}) {
                    carOpaque.box({x, y + sign * 0.064f, sillZ - 0.012f},
                                  {0.048f, 0.008f, 0.030f}, cast);
                    for (float dx : {-0.028f, 0.028f})
                        addBolt(carOpaque, {x + dx, y + sign * 0.072f, sillZ - 0.012f},
                                V3{0, sign, 0}, 0.0075f, 0.0070f, bolt, lod, machined);
                }
                for (float x : {toe + 0.10f, firewall - 0.10f}) {
                    carOpaque.box({x, y + sign * 0.065f, sillZ - 0.045f},
                                  {0.050f, 0.009f, 0.024f}, cast);
                    for (float dx : {-0.032f, 0.032f})
                        carOpaque.box({x + dx, y + sign * 0.075f, sillZ - 0.045f},
                                      {0.010f, 0.004f, 0.020f}, bolt);
                    carOpaque.box({x, y + sign * 0.075f, sillZ - 0.045f},
                                  {0.020f, 0.004f, 0.012f}, rubber);
                    addBolt(carOpaque, {x, y + sign * 0.080f, sillZ - 0.045f},
                            V3{0, sign, 0}, 0.009f, 0.008f, bolt, lod, machined);
                }
            }

            // 6. Floor pan plates, flange seams, stiffening ribs and center tunnel deck.
            {
                const float panelXMin = firewall + 0.015f;
                const float panelXMax = toe - 0.015f;
                const float panelXCenter = 0.5f * (panelXMin + panelXMax);
                const float panelHalfX = 0.5f * (panelXMax - panelXMin);
                for (float sign : {-1.0f, 1.0f}) {
                    const float yInner = sign * (tunnelY + 0.030f);
                    const float yOuter = sign * (sill - 0.070f);
                    const float yCenter = 0.5f * (yInner + yOuter);
                    const float yHalf = 0.5f * std::abs(yOuter - yInner);
                    carOpaque.box({panelXCenter, yCenter, -0.325f},
                                  {panelHalfX, yHalf, 0.007f}, floorColor);
                    const float yEdgeOut = sign * (sill - 0.082f);
                    const float yEdgeIn = sign * (tunnelY + 0.046f);
                    for (float yEdge : {yEdgeIn, yEdgeOut}) {
                        carOpaque.beam({panelXMin + 0.010f, yEdge, -0.316f},
                                       {panelXMax - 0.010f, yEdge, -0.316f},
                                       0.017f, 0.010f, 0.003f, cast);
                        addBoltRow(carOpaque, {panelXMin + 0.045f, yEdge, -0.310f},
                                   {panelXMax - 0.045f, yEdge, -0.310f}, V3{0, 0, 1},
                                   7, 0.0060f, 0.0055f, bolt, machined, lod);
                    }
                    const int ribCount = lod.scaledCount(3, 1);
                    for (int rib = 0; rib < ribCount; ++rib) {
                        const float t = (static_cast<float>(rib) + 1.0f) /
                                        static_cast<float>(ribCount + 1);
                        const float yRib = std::lerp(yEdgeIn, yEdgeOut, t);
                        carOpaque.beam({panelXMin + 0.025f, yRib, -0.317f},
                                       {panelXMax - 0.025f, yRib, -0.317f},
                                       0.014f, 0.008f, 0.0025f, cast);
                    }
                    const int crossRibs = lod.scaledCount(4, 1);
                    for (int rib = 0; rib < crossRibs; ++rib) {
                        const float t = (static_cast<float>(rib) + 0.5f) /
                                        static_cast<float>(crossRibs);
                        const float xRib = std::lerp(panelXMin + 0.04f, panelXMax - 0.04f, t);
                        carOpaque.beam({xRib, yEdgeIn, -0.317f}, {xRib, yEdgeOut, -0.317f},
                                       0.012f, 0.008f, 0.0025f, cast);
                    }
                }
                const float deckZ = -0.194f;
                carOpaque.box({panelXCenter, 0.0f, deckZ},
                              {panelHalfX, tunnelY + 0.015f, 0.007f}, alloy);
                carOpaque.box({panelXCenter, 0.0f, deckZ + 0.010f},
                              {0.130f, 0.110f, 0.005f}, alloy);
                for (float sx : {-1.0f, 1.0f}) for (float sy : {-1.0f, 1.0f})
                    addBolt(carOpaque, {panelXCenter + sx * 0.105f, sy * 0.085f, deckZ + 0.015f},
                            V3{0, 0, 1}, 0.0070f, 0.0065f, bolt, lod, machined);
                for (float sy : {-1.0f, 1.0f})
                    addBoltRow(carOpaque, {panelXMin + 0.050f, sy * 0.145f, deckZ + 0.008f},
                               {panelXMax - 0.050f, sy * 0.145f, deckZ + 0.008f}, V3{0, 0, 1},
                               8, 0.0065f, 0.0060f, bolt, machined, lod);
                const int deckRibs = lod.scaledCount(5, 2);
                for (int rib = 0; rib < deckRibs; ++rib) {
                    const float t = (static_cast<float>(rib) + 0.5f) /
                                    static_cast<float>(deckRibs);
                    const float xRib = std::lerp(panelXMax - 0.04f, panelXMin + 0.04f, t);
                    carOpaque.beam({xRib, -(tunnelY - 0.012f), deckZ + 0.011f},
                                   {xRib, tunnelY - 0.012f, deckZ + 0.011f},
                                   0.014f, 0.008f, 0.0025f, cast);
                }
            }

            // 7. Stepped cutaway firewall/bulkhead plate, grommeted ports and
            // bolted header flange. The structural header itself is a frame member.
            {
                const float bx = firewall;
                carOpaque.box({bx, 0.0f, -0.255f}, {0.007f, 0.24f, 0.070f}, alloy);
                addRing(carOpaque, {bx - 0.008f, 0.0f, -0.255f}, V3{-1, 0, 0},
                        0.036f, 0.048f, 0.010f, lod.scaledSegments(20, 10), bronze);
                carOpaque.cylinder({bx - 0.004f, 0.0f, -0.255f}, {bx - 0.010f, 0.0f, -0.255f},
                                    0.0365f, 0.0365f, lod.scaledSegments(20, 10), dark);
                addBoltRow(carOpaque, {bx - 0.009f, -0.20f, -0.318f},
                           {bx - 0.009f, 0.20f, -0.318f}, V3{-1, 0, 0},
                           5, 0.0055f, 0.0050f, bolt, machined, lod);
                for (float sign : {-1.0f, 1.0f}) {
                    carOpaque.box({bx, sign * 0.355f, -0.245f}, {0.007f, 0.155f, 0.075f}, alloy);
                    carOpaque.box({bx, sign * 0.455f, -0.095f}, {0.007f, 0.070f, 0.130f}, alloy);
                    carOpaque.box({bx, sign * 0.500f, 0.085f}, {0.008f, 0.085f, 0.032f}, cast);
                    for (float z : {-0.285f, -0.215f})
                        carOpaque.box({bx - 0.010f, sign * 0.355f, z},
                                      {0.005f, 0.135f, 0.005f}, cast);
                    const std::array<V3, 2> ports{{
                        {bx - 0.008f, sign * 0.300f, -0.245f},
                        {bx - 0.008f, sign * 0.410f, -0.245f}}};
                    for (std::size_t portIndex = 0; portIndex < ports.size(); ++portIndex) {
                        const float pr = portIndex == 0 ? 0.030f : 0.022f;
                        addRing(carOpaque, ports[portIndex], V3{-1, 0, 0}, pr, pr + 0.011f, 0.010f,
                                lod.scaledSegments(18, 10), bronze);
                        carOpaque.cylinder(ports[portIndex] + V3{0.004f, 0, 0},
                                           ports[portIndex] - V3{0.002f, 0, 0},
                                           pr + 0.001f, pr + 0.001f,
                                           lod.scaledSegments(18, 10), dark);
                        addBoltCircle(carOpaque, ports[portIndex] - V3{0.002f, 0, 0},
                                      V3{-1, 0, 0}, pr + 0.019f, 4, 0.0045f, 0.0040f,
                                      bolt, machined, lod, 0.7854f);
                    }
                    addBoltRow(carOpaque, {bx - 0.009f, sign * 0.220f, -0.318f},
                               {bx - 0.009f, sign * 0.500f, -0.318f}, V3{-1, 0, 0},
                               6, 0.0055f, 0.0050f, bolt, machined, lod);
                    addBoltRow(carOpaque, {bx - 0.009f, sign * 0.520f, -0.215f},
                               {bx - 0.009f, sign * 0.520f, 0.040f}, V3{-1, 0, 0},
                               6, 0.0055f, 0.0050f, bolt, machined, lod);
                    addBoltRow(carOpaque, {bx - 0.009f, sign * 0.390f, 0.040f},
                               {bx - 0.009f, sign * 0.540f, 0.040f}, V3{-1, 0, 0},
                               4, 0.0055f, 0.0050f, bolt, machined, lod);
                }
                const float headerHalfY = sill * 0.86f;
                addBoltRow(carOpaque, {bx - 0.034f, -headerHalfY, 0.215f},
                           {bx - 0.034f, headerHalfY, 0.215f}, V3{-1, 0, 0},
                           8, 0.0060f, 0.0055f, bolt, machined, lod);
            }

            // 8. Front and rear tow hooks bolted to the bumper beams.
            {
                const V3 frontMount{frontBumperX + 0.0375f + 0.012f, 0.30f, railZ};
                carOpaque.box(frontMount, {0.022f, 0.050f, 0.048f}, cast);
                const V3 frontEye{frontMount.x + 0.058f, 0.30f, railZ};
                carOpaque.cylinder({frontMount.x + 0.020f, 0.30f, railZ}, frontEye,
                                   0.016f, 0.016f, lod.scaledSegments(12, 6), bolt);
                addRing(carOpaque, frontEye + V3{0.020f, 0, 0}, V3{0, 1, 0},
                        0.022f, 0.038f, 0.016f, lod.scaledSegments(20, 10), bolt);
                for (float dz : {-0.030f, 0.030f}) for (float dy : {-0.032f, 0.032f})
                    addBolt(carOpaque, {frontMount.x + 0.022f, 0.30f + dy, railZ + dz},
                            V3{1, 0, 0}, 0.0065f, 0.0060f, bolt, lod, machined);
                const V3 rearMount{rearBumperX - 0.0375f - 0.012f, -0.30f, rearCrashZ};
                carOpaque.box(rearMount, {0.022f, 0.050f, 0.048f}, cast);
                const V3 rearEye{rearMount.x - 0.058f, -0.30f, rearCrashZ};
                carOpaque.cylinder({rearMount.x - 0.020f, -0.30f, rearCrashZ}, rearEye,
                                   0.016f, 0.016f, lod.scaledSegments(12, 6), bolt);
                addRing(carOpaque, rearEye - V3{0.020f, 0, 0}, V3{0, 1, 0},
                        0.022f, 0.038f, 0.016f, lod.scaledSegments(20, 10), bolt);
                for (float dz : {-0.030f, 0.030f}) for (float dy : {-0.032f, 0.032f})
                    addBolt(carOpaque, {rearMount.x - 0.022f, -0.30f + dy, rearCrashZ + dz},
                            V3{-1, 0, 0}, 0.0065f, 0.0060f, bolt, lod, machined);
            }

            // 9. Phase 7B chassis-fixed steering hardware: rack housing/mounts and
            // exposed pinion tower, dash/bulkhead pass-through grommet/bracket,
            // cabin bearing support, column tube and shroud. The sliding rack bar,
            // pinion gear/shaft, universal joints, shafts, steering wheel/paddles,
            // accordion boots and tie rods are built per-frame in the dynamic mesh.
            {
                const SteeringLayout steer = makeSteeringLayout(cfg, info);
                const float rackX = steer.rackX, rackZ = steer.rackZ;
                const int rackSides = lod.scaledSegments(20, 10);
                carOpaque.cylinder({rackX, -0.255f, rackZ}, {rackX, 0.255f, rackZ},
                                    0.030f, 0.030f, rackSides, cast);
                addCastRibs(carOpaque, {rackX, 0.0f, rackZ + 0.030f}, V3{0, 0, 1}, V3{0, 1, 0},
                            0.34f, 0.036f, 4, 0.010f, 0.007f, cast, lod);
                for (float sign : {-1.0f, 1.0f}) {
                    addRing(carOpaque, {rackX, sign * 0.255f, rackZ}, V3{0, 1, 0},
                            0.012f, 0.034f, 0.014f, rackSides, machined);
                    const V3 bushing{rackX, sign * 0.185f, rackZ};
                    addRing(carOpaque, bushing, V3{0, 1, 0}, 0.030f, 0.044f, 0.050f,
                            lod.scaledSegments(16, 8), rubber);
                    carOpaque.box(bushing, {0.044f, 0.026f, 0.020f}, cast);
                    addBolt(carOpaque, bushing + V3{0, 0, 0.038f}, V3{0, 0, 1},
                            0.008f, 0.007f, bolt, lod, machined);
                    const V3 crossNode{f + 0.20f, sign * 0.185f, railZ + 0.028f};
                    carOpaque.beam(bushing - V3{0, 0, 0.030f}, crossNode,
                                   0.040f, 0.036f, 0.008f, cast);
                    addGusset(carOpaque, bushing - V3{0, 0, 0.030f},
                              V3{0, 0, -0.080f}, V3{f + 0.20f - rackX, 0, 0}, 0.009f, cast);
                    carOpaque.box(crossNode, {0.038f, 0.034f, 0.012f}, cast);
                    addBolt(carOpaque, {crossNode.x, crossNode.y, crossNode.z + 0.018f},
                            V3{0, 0, 1}, 0.008f, 0.007f, bolt, lod, machined);
                    // Rear toe-link chassis pickup (fixed inner point for rear links).
                    carOpaque.cylinder({r - 0.11f - 0.025f, sign * 0.34f, -0.16f},
                                       {r - 0.11f + 0.025f, sign * 0.34f, -0.16f},
                                       0.020f, 0.020f, lod.scaledSegments(12, 6), cast);
                }
                // Pinion tower with open front/back windows exposing the rotating gear.
                {
                    const float towerBaseTop = rackZ + 0.034f;
                    const float towerRingZ = steer.pinionCenter.z + 0.014f;
                    const int towerSides = lod.scaledSegments(18, 9);
                    carOpaque.cylinder({rackX, steer.rackPinionY, rackZ - 0.010f},
                                       {rackX, steer.rackPinionY, towerBaseTop},
                                       0.029f, 0.025f, towerSides, cast);
                    addRing(carOpaque, {rackX, steer.rackPinionY, towerRingZ}, V3{0, 0, 1},
                            0.014f, 0.031f, 0.012f, towerSides, cast);
                    const float webHalf = (towerRingZ - towerBaseTop) * 0.5f + 0.003f;
                    for (float side : {-1.0f, 1.0f})
                        carOpaque.box({rackX + side * 0.026f, steer.rackPinionY,
                                       (towerBaseTop + towerRingZ) * 0.5f},
                                      {0.005f, 0.017f, std::max(0.006f, webHalf)}, cast);
                    for (float side : {-1.0f, 1.0f})
                        addBolt(carOpaque, {rackX + side * 0.022f, steer.rackPinionY,
                                           towerRingZ + 0.006f},
                                V3{0, 0, 1}, 0.0065f, 0.0055f, bolt, lod, machined);
                    addRing(carOpaque, {rackX, steer.rackPinionY, towerBaseTop + 0.002f},
                            V3{0, 0, 1}, 0.024f, 0.032f, 0.007f, towerSides, machined);
                }
                // Cabin column bearing support bracket tied to the dash cross-member.
                {
                    const V3 upAxis = steer.upperAxis;
                    const V3 bearing = steer.supportBearing;
                    const V3 armBase{steer.dashCrossX, 0.415f, steer.dashCrossTopZ};
                    const V3 armTop = bearing + V3{0, 0, -0.030f};
                    addRing(carOpaque, bearing, upAxis, 0.023f, 0.033f, 0.020f,
                            lod.scaledSegments(18, 9), cast);
                    carOpaque.beam(armBase, armTop, 0.030f, 0.026f, 0.005f, cast);
                    carOpaque.box(armTop, {0.026f, 0.028f, 0.012f}, cast);
                    addBolt(carOpaque, armBase + V3{0, 0, 0.013f}, V3{0, 0, 1},
                            0.008f, 0.007f, bolt, lod, machined);
                    addBolt(carOpaque, armBase + V3{0, 0.090f, 0.013f}, V3{0, 0, 1},
                            0.008f, 0.007f, bolt, lod, machined);
                    addGusset(carOpaque, armBase, V3{0, 0.045f, 0}, armTop - armBase,
                              0.007f, cast);
                    addBolt(carOpaque, armTop + V3{0.020f, 0.018f, 0.0f}, V3{0, 0, 1},
                            0.007f, 0.006f, bolt, lod, machined);
                }
                // Dash/cowl bulkhead pass-through grommet on a bolted cast frame
                // bracket tied down to the dash cross-member top face.
                {
                    const V3 axis = steer.intermediateAxis;
                    const V3 ref = std::abs(axis.z) > 0.92f ? V3{1, 0, 0} : V3{0, 0, 1};
                    const V3 u = unit(cross(axis, ref));
                    const V3 v = cross(axis, u);
                    const V3 g = steer.grommetCenter;
                    const float neckBottom = steer.dashCrossTopZ;
                    const float neckTop = std::max(neckBottom + 0.012f, g.z - 0.032f);
                    addRing(carOpaque, g, axis, 0.019f, 0.036f, 0.022f,
                            lod.scaledSegments(20, 10), rubber);
                    carOpaque.box({steer.dashCrossX, g.y, (neckBottom + neckTop) * 0.5f},
                                  {0.026f, 0.030f, (neckTop - neckBottom) * 0.5f + 0.002f}, cast);
                    addBolt(carOpaque, {steer.dashCrossX, g.y - 0.040f, steer.dashCrossTopZ + 0.004f},
                            V3{0, 0, 1}, 0.008f, 0.007f, bolt, lod, machined);
                    addBolt(carOpaque, {steer.dashCrossX, g.y + 0.040f, steer.dashCrossTopZ + 0.004f},
                            V3{0, 0, 1}, 0.008f, 0.007f, bolt, lod, machined);
                    const M4 saved = carOpaque.model;
                    carOpaque.setModel(saved * M4::translation(g) * orientedBasis(u, v, axis));
                    const float plateHalfZ = 0.006f;
                    for (float side : {-1.0f, 1.0f}) {
                        carOpaque.box({side * 0.056f, 0.0f, 0.0f},
                                      {0.018f, 0.054f, plateHalfZ}, cast);
                        carOpaque.box({0.0f, side * 0.052f, 0.0f},
                                      {0.038f, 0.014f, plateHalfZ}, cast);
                    }
                    for (float sx : {-1.0f, 1.0f}) for (float sy : {-1.0f, 1.0f})
                        addBolt(carOpaque, {sx * 0.056f, sy * 0.040f, plateHalfZ},
                                V3{0, 0, 1}, 0.007f, 0.006f, bolt, lod, machined);
                    carOpaque.setModel(saved);
                }
                // Cabin fixed column tube and carbon clamshell shroud.
                {
                    const V3 axis = steer.upperAxis;
                    const V3 tubeStart = steer.cabinJoint + axis * 0.040f;
                    const V3 tubeEnd = steer.cabinJoint + axis * 0.155f;
                    const V3 shroudStart = steer.cabinJoint + axis * 0.030f;
                    const V3 shroudEnd = steer.cabinJoint + axis * 0.110f;
                    const int sides = lod.scaledSegments(18, 9);
                    carOpaque.cylinder(tubeStart, tubeEnd, 0.026f, 0.023f, sides, cast);
                    addPipeClamp(carOpaque, tubeEnd - axis * 0.012f, axis, 0.023f, 0.012f,
                                 bolt, bolt, lod, true, 16);
                    addRing(carOpaque, tubeEnd, axis, 0.021f, 0.028f, 0.008f, sides, machined);
                    carOpaque.cylinder(shroudStart, shroudEnd, 0.033f, 0.029f, sides, dark);
                    addRing(carOpaque, shroudStart, axis, 0.027f, 0.035f, 0.009f, sides, machined);
                    addRing(carOpaque, shroudEnd, axis, 0.025f, 0.031f, 0.007f, sides, bolt);
                    addCastRibs(carOpaque, steer.cabinJoint + axis * 0.070f +
                                steer.wheelUp * 0.031f, steer.wheelUp, axis, 0.060f, 0.030f,
                                3, 0.006f, 0.004f, dark, lod);
                }
            }

            // 10. Chassis-fixed brake hard lines with clips and body-side fittings.
            {
                const float junctionX = firewall + 0.02f;
                carOpaque.box({junctionX, 0.0f, -0.290f}, {0.018f, 0.22f, 0.026f}, cast);
                for (int cornerIndex = 0; cornerIndex < 4; ++cornerIndex) {
                    const float sign = (cornerIndex == 0 || cornerIndex == 2) ? 1.0f : -1.0f;
                    const V3 anchor = brakeBodyAnchor(cfg, cornerIndex);
                    std::vector<V3> points;
                    if (cornerIndex < 2) {
                        points = {{junctionX, sign * 0.20f, -0.288f},
                                  {toe + 0.15f, sign * 0.42f, -0.300f},
                                  {f + 0.05f, sign * (p + 0.04f), -0.285f},
                                  {anchor.x - 0.12f, anchor.y, -0.235f},
                                  {anchor.x + 0.02f, anchor.y, anchor.z}};
                    } else {
                        points = {{junctionX, sign * 0.20f, -0.288f},
                                  {(firewall + r) * 0.5f, sign * 0.40f, -0.300f},
                                  {r + 0.18f, sign * (p + 0.04f), -0.285f},
                                  {anchor.x + 0.12f, anchor.y, -0.235f},
                                  {anchor.x - 0.02f, anchor.y, anchor.z}};
                    }
                    carOpaque.smoothTube(points, 0.0045f, bronze, lod.scaledSegments(8, 4));
                    const V3 fitDir = unit(anchor - points[points.size() - 2]);
                    addBolt(carOpaque, anchor, fitDir, 0.008f, 0.007f, bolt, lod, machined);
                    addPipeClamp(carOpaque, points[1], unit(points[2] - points[0]),
                                 0.0045f, 0.008f, bolt, bolt, lod, false, 10);
                }
            }

            // 11. Anti-roll bar rubber bushings/clamps and pedestal brackets on the
            // new lower crossmembers.
            for (int axleIndex = 0; axleIndex < 2; ++axleIndex) {
                const float barX = antiRollBarX(cfg, axleIndex);
                for (float sign : {-1.0f, 1.0f}) {
                    const V3 center{barX, sign * kAntiRollBushingY, kAntiRollBarZ};
                    if (axleIndex == 0) {
                        carOpaque.box({barX, sign * kAntiRollBushingY, -0.150f},
                                      {0.026f, 0.032f, 0.050f}, cast);
                        addGusset(carOpaque, {barX, sign * kAntiRollBushingY + sign * 0.026f, -0.200f},
                                  V3{0, 0, 0.090f}, V3{0, sign * 0.045f, 0}, 0.008f, cast);
                        addBolt(carOpaque, {barX, sign * (kAntiRollBushingY + 0.034f), -0.150f},
                                V3{0, sign, 0}, 0.008f, 0.007f, bolt, lod, machined);
                    }
                    addRing(carOpaque, center, V3{0, 1, 0}, 0.012f, 0.034f, 0.050f,
                            lod.scaledSegments(18, 9), rubber);
                    addRing(carOpaque, center, V3{0, 1, 0}, 0.033f, 0.039f, 0.022f,
                            lod.scaledSegments(18, 9), bolt);
                    carOpaque.box({barX, sign * kAntiRollBushingY, kAntiRollBarZ + 0.040f},
                                  {0.028f, 0.026f, 0.010f}, bolt);
                    for (float dy : {-0.017f, 0.017f})
                        addBolt(carOpaque, {barX, sign * kAntiRollBushingY + dy,
                                           kAntiRollBarZ + 0.049f}, V3{0, 0, 1},
                                0.007f, 0.0065f, bolt, lod, machined);
                }
            }

            // 12. Front cooling pack (three heat exchangers) mounted on the new
            // cooling/crash crossmembers with clamped coolant hoses.
            {
                const Color core = palette("cast_iron");
                const Color fin = palette("cast_aluminium");
                const float coolingCrossX = frontCrashRootX;
                const float crashCrossX = frontCrashMidX;
                const float supportTopZ = railZ + 0.0275f;
                const auto radiator = [&](float x, float y, float halfWidth,
                                          float bottom, float top) {
                    const float h = (top - bottom) * 0.5f, z = (top + bottom) * 0.5f;
                    carOpaque.box({x, y, z}, {0.035f, halfWidth, h}, core);
                    for (float side : {-1.0f, 1.0f}) {
                        carOpaque.beam({x, y + side * halfWidth, bottom},
                                       {x, y + side * halfWidth, top},
                                       0.065f, 0.028f, 0.004f, alloy);
                        carOpaque.beam({x, y - halfWidth, z + side * h},
                                       {x, y + halfWidth, z + side * h},
                                       0.028f, 0.033f, 0.004f, alloy);
                        carOpaque.cylinder({x + 0.018f, y + side * halfWidth, bottom + 0.025f},
                                           {x + 0.042f, y + side * halfWidth, bottom + 0.025f},
                                           0.010f, 0.010f, 12, cast);
                    }
                    for (int row = 1; row < 20; ++row) {
                        const float fz = bottom + (top - bottom) * row / 20.0f;
                        carOpaque.box({x + 0.037f, y, fz},
                                      {0.003f, halfWidth - 0.018f, 0.0016f}, fin);
                    }
                    for (float side : {-1.0f, 1.0f}) {
                        const float sy = y + side * halfWidth * 0.45f;
                        carOpaque.beam({x, sy, bottom}, {x, sy, supportTopZ},
                                       0.030f, 0.030f, 0.006f, cast);
                    }
                };
                radiator(crashCrossX, 0.0f, 0.21f, -0.175f, 0.015f);
                for (float sign : {-1.0f, 1.0f}) {
                    radiator(coolingCrossX, sign * 0.40f, 0.145f, -0.160f, 0.095f);
                    const V3 sidePort{coolingCrossX - 0.035f, sign * 0.30f, -0.135f};
                    const V3 centrePort{crashCrossX - 0.035f, sign * 0.17f, -0.155f};
                    for (V3 port : {sidePort, centrePort})
                        carOpaque.cylinder(port, port - V3{0.035f, 0, 0}, 0.021f, 0.020f, 16, cast);
                    addPipeClamp(carOpaque, sidePort - V3{0.020f, 0, 0}, V3{1, 0, 0},
                                 0.021f, 0.011f, bolt, bolt, lod, true, 16);
                    addPipeClamp(carOpaque, centrePort - V3{0.020f, 0, 0}, V3{1, 0, 0},
                                 0.021f, 0.011f, bolt, bolt, lod, true, 16);
                    const V3 junction{f + 0.18f, sign * 0.31f, -0.18f};
                    const int hoseSides = lod.scaledSegments(16, 8);
                    carOpaque.smoothTube({sidePort, {f + 0.28f, sign * 0.30f, -0.15f}, junction},
                                         0.016f, hose, hoseSides);
                    carOpaque.smoothTube({centrePort, {f + 0.34f, sign * 0.18f, -0.19f}, junction},
                                         0.014f, hose, hoseSides);
                    carOpaque.cylinder(junction + V3{0.035f, 0, 0},
                                       junction - V3{0.035f, 0, 0}, 0.022f, 0.022f, 16, cast);
                    addWeldCollar(carOpaque, junction + V3{0.018f, 0, 0}, V3{1, 0, 0},
                                  0.022f, 0.010f, machined, lod, 16);
                    carOpaque.smoothTube({junction, {f - 0.10f, sign * 0.35f, -0.19f},
                        {toe, sign * 0.35f, -0.20f}, {firewall, sign * 0.35f, -0.20f},
                        {engineOrigin.x + forwardStation + 0.12f, sign * 0.16f,
                         engineOrigin.z - 0.015f}}, 0.018f, hose, hoseSides);
                    for (float x : {toe, firewall})
                        carOpaque.beam({x, sign * 0.35f, -0.20f},
                                       {x, sign * 0.35f, sillZ + 0.030f},
                                       0.025f, 0.025f, 0.004f, cast);
                }
            }

            // 13. Engine and transaxle mounts on the connected rear frame rails and
            // rear lower crossmember.
            {
                const float mountZ = engineOrigin.z - 0.0775f;
                const int mountSides = lod.scaledSegments(16, 8);
                for (float sign : {-1.0f, 1.0f}) {
                    carOpaque.cylinder({mountX, sign * 0.095f, engineOrigin.z - 0.102f},
                                       {mountX, sign * 0.095f, engineOrigin.z - 0.052f},
                                       0.034f, 0.029f, mountSides, hose);
                    addRing(carOpaque, {mountX, sign * 0.095f, mountZ - 0.018f}, V3{0, 0, 1},
                            0.018f, 0.037f, 0.006f, mountSides, machined);
                    addRing(carOpaque, {mountX, sign * 0.095f, mountZ + 0.012f}, V3{0, 0, 1},
                            0.016f, 0.032f, 0.006f, mountSides, machined);
                    carOpaque.box({mountX, sign * 0.108f, engineOrigin.z - 0.060f},
                                  {0.034f, 0.012f, 0.022f}, cast);
                    for (float dx : {-0.020f, 0.020f})
                        addBolt(carOpaque, {mountX + dx, sign * 0.120f, engineOrigin.z - 0.060f},
                                V3{0, sign, 0}, 0.007f, 0.007f, bolt, lod, machined);
                    addBolt(carOpaque, {mountX, sign * 0.095f, engineOrigin.z - 0.102f},
                            V3{0, 0, -1}, 0.008f, 0.007f, bolt, lod, machined);
                    const float transX = r - 0.20f;
                    // Transaxle mounting lug cast into the casing underside with a
                    // rubber isolation bobbin and retaining washer/bolt.
                    carOpaque.box({transX, sign * 0.13f, -0.196f},
                                  {0.042f, 0.032f, 0.012f}, cast);
                    carOpaque.cylinder({transX, sign * 0.13f, -0.208f},
                                       {transX, sign * 0.13f, -0.236f},
                                       0.031f, 0.027f, mountSides, hose);
                    addRing(carOpaque, {transX, sign * 0.13f, -0.204f}, V3{0, 0, 1},
                            0.016f, 0.034f, 0.006f, mountSides, machined);
                    addRing(carOpaque, {transX, sign * 0.13f, -0.232f}, V3{0, 0, 1},
                            0.014f, 0.030f, 0.006f, mountSides, machined);
                    addBolt(carOpaque, {transX, sign * 0.13f, -0.236f}, V3{0, 0, -1},
                            0.008f, 0.007f, bolt, lod, machined);
                }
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
            const EngineVisualLayout L=engineVisualLayout(cfg,info);
            const float x0=engineOrigin.x+minStation-0.045f, x1=engineOrigin.x+maxStation+0.045f;
            carOpaque.beam({x0,0,engineOrigin.z-0.073f},{x1,0,engineOrigin.z-0.073f},0.14f,0.056f,0.012f,cast);
            // Detailed lower crankcase: cast side skirts, main bearing webs and
            // caps, a shallow dry-sump oil pan, flange fasteners, ribs and drain
            // plug. Everything below the crank centreline keeps the moving crank
            // train visible through the open upper block.
            {
                const Color iron=palette("cast_iron");
                const Color oilPan=palette("cast_aluminium");
                const Color bronze=palette("bronze");
                const Color steel=palette("steel");
                const float railZ=engineOrigin.z-0.073f;
                for(float sign:{-1.f,1.f}) {
                    const float skirtY=sign*bore*0.86f;
                    carOpaque.beam({x0+0.012f,skirtY,railZ+0.030f},
                                   {x1-0.012f,skirtY,railZ+0.030f},
                                   0.020f,0.052f,0.006f,cast);
                    addCastRibs(carOpaque,{engineOrigin.x,skirtY+sign*0.010f,railZ+0.030f},
                                V3{0,sign,0},V3{1,0,0},(x1-x0)-0.040f,0.032f,3,
                                0.006f,0.006f,cast,lod);
                }
                const int mainCount=info.count+1;
                for(int k=0;k<mainCount;++k) {
                    const float t=mainCount>1?static_cast<float>(k)/
                        static_cast<float>(mainCount-1):0.0f;
                    const float x=std::lerp(x0+0.030f,x1-0.030f,t);
                    carOpaque.box({x,0,railZ+0.010f},{0.0065f,bore*0.92f,0.017f},iron);
                    for(float sign:{-1.f,1.f})
                        addBolt(carOpaque,{x,sign*bore*0.94f,railZ+0.010f},
                                V3{0,sign,0},0.007f,0.007f,machined,lod,machined);
                }
                const float panTop=engineOrigin.z-0.104f;
                const float panZ=panTop-0.022f;
                carOpaque.beam({x0+0.015f,0,panZ},{x1-0.015f,0,panZ},
                               0.108f,0.044f,0.010f,oilPan);
                const float bulgeX0=std::lerp(x0+0.015f,x1-0.015f,0.28f);
                const float bulgeX1=std::lerp(x0+0.015f,x1-0.015f,0.62f);
                const float bulgeZ=panZ-0.028f;
                carOpaque.beam({bulgeX0,0,bulgeZ},{bulgeX1,0,bulgeZ},
                               0.084f,0.026f,0.008f,oilPan);
                addCastRibs(carOpaque,{0.5f*(bulgeX0+bulgeX1),0,bulgeZ-0.013f},
                            V3{0,0,-1},V3{1,0,0},(bulgeX1-bulgeX0)-0.020f,0.062f,
                            4,0.008f,0.006f,cast,lod);
                const int panBolts=info.count+1;
                for(float sign:{-1.f,1.f}) {
                    const float flangeY=sign*0.056f;
                    carOpaque.beam({x0+0.020f,flangeY,panTop-0.004f},
                                   {x1-0.020f,flangeY,panTop-0.004f},
                                   0.016f,0.008f,0.003f,machined);
                    for(int k=0;k<panBolts;++k) {
                        const float t=panBolts>1?static_cast<float>(k)/
                            static_cast<float>(panBolts-1):0.0f;
                        const float x=std::lerp(x0+0.036f,x1-0.036f,t);
                        addBolt(carOpaque,{x,sign*0.064f,panTop-0.004f},
                                V3{0,sign,0},0.0055f,0.006f,steel,lod,machined);
                    }
                    addCastRibs(carOpaque,{engineOrigin.x,sign*0.054f,panZ},
                                V3{0,sign,0},V3{1,0,0},(x1-x0)-0.060f,0.030f,
                                2,0.006f,0.005f,cast,lod);
                }
                const V3 drain{x0+0.040f,-0.040f,panZ-0.010f};
                carOpaque.cylinder(drain,drain+V3{0,-0.012f,0},0.009f,0.009f,
                                   lod.scaledSegments(12,6),bronze);
                addBolt(carOpaque,drain+V3{0,-0.015f,0},V3{0,-1,0},0.010f,0.008f,
                        steel,lod,bronze);
                const V3 dipBase{x0+0.060f,-0.062f,panZ+0.006f};
                const V3 dipTop{x0+0.060f,-0.078f,engineOrigin.z+0.060f};
                carOpaque.smoothTube({dipBase,{dipBase.x-0.012f,-0.072f,panZ+0.060f},
                                      dipTop},0.0048f,steel,lod.scaledSegments(12,6));
                addRing(carOpaque,dipTop+V3{0.006f,0,0.006f},V3{0,0,1},0.006f,0.013f,
                        0.005f,lod.scaledSegments(12,6),bronze);
            }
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
                // Sectional head: gasket plate, thin deck flange, side casting
                // walls and machined valve-cover perimeter rails leave the
                // central valve/cam cutaway fully visible.
                carOpaque.box(base+axis*(deck+0.002f),{bore*0.50f,bore*0.67f,0.003f},gasket,bank);
                carOpaque.box(base+axis*(deck+0.010f),{bore*0.50f,bore*0.68f,0.006f},cast,bank);
                for(float sign:{-1.f,1.f}) {
                    const V3 wallCenter=base+axis*(deck+0.041f)+side*(sign*bore*0.585f);
                    carOpaque.box(wallCenter,{bore*0.47f,bore*0.095f,0.025f},cast,bank);
                    const V3 railCenter=base+axis*(deck+0.070f)+side*(sign*bore*0.585f);
                    carOpaque.box(railCenter,{bore*0.44f,bore*0.060f,0.006f},machined,bank);
                    addBolt(carOpaque,base+axis*(deck+0.076f)+side*(sign*bore*0.585f),
                            axis,0.008f,0.007f,machined,lod,machined);
                    addCastRibs(carOpaque,base+axis*(deck+0.040f)+side*(sign*bore*0.69f),
                                unit(side*sign),V3{1,0,0},bore*0.72f,0.035f,2,
                                0.006f,0.006f,cast,lod);
                }
                for(float signX:{-1.f,1.f}) {
                    carOpaque.box(base+axis*(deck+0.034f)+V3{signX*bore*0.455f,0,0},
                                  {0.006f,bore*0.58f,0.015f},cast,bank);
                }
                for(float sign:{-1.f,1.f}) {
                    const V3 edge=base+side*(sign*bore*0.59f);
                    carOpaque.beam(edge+axis*0.055f,edge+axis*(deck-0.008f),0.022f,0.022f,0.005f,cast);
                }
                carOpaque.cylinder(base+axis*(deck-0.045f),base+axis*(deck-0.004f),
                                   bore*0.53f,bore*0.53f,
                                   std::max(12,lod.scaledSegments(28,12)),machined,false);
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
                const float plenumWidth=info.intakePlenums==1?0.18f:0.086f;
                carOpaque.beam({engineOrigin.x-lengthX*0.5f,y,plenumZ},
                               {engineOrigin.x+lengthX*0.5f,y,plenumZ},plenumWidth,0.070f,0.016f,dark);
                addCastRibs(carOpaque,{engineOrigin.x,y,plenumZ+0.035f},V3{0,0,1},V3{1,0,0},
                            lengthX*0.72f,plenumWidth*0.55f,3,0.010f,0.006f,intakeMetal,lod);
                for(float sideSign:{-1.f,1.f}) {
                    addCastRibs(carOpaque,{engineOrigin.x,y+sideSign*(plenumWidth*0.5f+0.001f),plenumZ},
                                V3{0,sideSign,0},V3{1,0,0},lengthX*0.72f,0.040f,2,
                                0.008f,0.005f,cast,lod);
                }
                for(float endSign:{-1.f,1.f}) {
                    const float xEnd=engineOrigin.x+endSign*lengthX*0.5f;
                    const float frameX=xEnd+endSign*0.004f;
                    for(float sz:{-1.f,1.f}) {
                        carOpaque.box({frameX,y,plenumZ+sz*0.039f},
                                      {0.006f,plenumWidth*0.5f+0.006f,0.004f},cast);
                    }
                    for(float sy:{-1.f,1.f}) {
                        const float frameY=y+sy*(plenumWidth*0.5f+0.004f);
                        carOpaque.box({frameX,frameY,plenumZ},
                                      {0.006f,0.005f,0.034f},cast);
                        for(float sz:{-1.f,1.f}) {
                            addBolt(carOpaque,{xEnd+endSign*0.010f,frameY,plenumZ+sz*0.020f},
                                    {endSign,0,0},0.0055f,0.006f,machined,lod,steel);
                        }
                    }
                }
            }
            const float intakeRadius=static_cast<float>(info.intakeDiameter*0.5+0.0015);
            const float headerRadius=static_cast<float>(info.exhaustDiameter*0.5+0.0015);
            const int headerSides=lod.scaledSegments(24,10);
            const int tailSides=lod.scaledSegments(24,10);
            const float throatRadius=static_cast<float>(info.throttleDiameter*0.5+0.0025);
            const float airboxRadius=static_cast<float>(info.airboxDiameter*0.5+0.0015);
            // Front crankshaft pulley with belt grooves, harmonic damper ring
            // and trigger wheel. Rotating hub fasteners/timing marks are added
            // by buildVehicleVisualDynamic so they follow engineAngle.
            {
                const float pulleyX=L.pulleyX;
                const float pulleyRadius=L.crankPulleyRadius;
                addGroovedPulley(carOpaque,{pulleyX,0,engineOrigin.z},V3{1,0,0},
                                 pulleyRadius,0.032f,3,machined,lod,24);
                addRing(carOpaque,{pulleyX-0.004f,0,engineOrigin.z},V3{1,0,0},
                        pulleyRadius*0.62f,pulleyRadius+0.011f,0.020f,
                        lod.scaledSegments(28,12),palette("cast_iron"));
                addRing(carOpaque,{pulleyX+0.014f,0,engineOrigin.z},V3{1,0,0},
                        pulleyRadius*0.28f,pulleyRadius*0.50f,0.006f,
                        lod.scaledSegments(20,10),steel);
            }
            // Accessory drive: water pump, alternator, starter, brackets,
            // grooved pulleys and a serpentine belt. Bodies sit ahead of the
            // front pulley plane so they do not hide the exposed valvetrain.
            {
                const int accSegments=lod.scaledSegments(20,10);
                const Color iron=palette("cast_iron");
                const Color bronze=palette("bronze");
                const V3 wp=L.waterPumpPulley;
                carOpaque.cylinder({L.x1-0.012f,wp.y,wp.z},{L.pulleyX+0.022f,wp.y,wp.z},
                                   0.034f,0.040f,accSegments,cast);
                carOpaque.cylinder({L.pulleyX+0.022f,wp.y,wp.z},{L.pulleyX+0.081f,wp.y,wp.z},
                                   0.040f,0.038f,accSegments,cast);
                addRing(carOpaque,{L.pulleyX+0.022f,wp.y,wp.z},V3{1,0,0},0.036f,0.053f,
                        0.008f,lod.scaledSegments(24,12),machined);
                addBoltCircle(carOpaque,{L.pulleyX+0.027f,wp.y,wp.z},V3{1,0,0},0.045f,4,
                              0.0055f,0.006f,steel,steel,lod);
                addRing(carOpaque,{L.pulleyX+0.082f,wp.y,wp.z},V3{1,0,0},0.010f,0.040f,
                        0.008f,lod.scaledSegments(24,12),iron);
                addCastRibs(carOpaque,{L.pulleyX+0.050f,wp.y,wp.z+0.040f},V3{0,0,1},
                            V3{1,0,0},0.045f,0.036f,3,0.007f,0.006f,cast,lod);
                addGroovedPulley(carOpaque,wp,V3{1,0,0},L.waterPumpPulleyRadius,0.026f,2,
                                 machined,lod,20);
                const V3 alt=L.alternatorPulley;
                carOpaque.cylinder({L.pulleyX+0.018f,alt.y,alt.z},
                                   {L.pulleyX+0.101f,alt.y,alt.z},
                                   0.050f,0.048f,accSegments,cast);
                carOpaque.cylinder({L.pulleyX+0.101f,alt.y,alt.z},
                                   {L.pulleyX+0.115f,alt.y,alt.z},
                                   0.034f,0.030f,lod.scaledSegments(16,8),iron);
                addRing(carOpaque,{L.pulleyX+0.105f,alt.y,alt.z},V3{1,0,0},0.030f,0.047f,
                        0.008f,lod.scaledSegments(24,12),machined);
                addBoltCircle(carOpaque,{L.pulleyX+0.109f,alt.y,alt.z},V3{1,0,0},0.039f,4,
                              0.0055f,0.006f,steel,steel,lod);
                addCastRibs(carOpaque,{L.pulleyX+0.060f,alt.y,alt.z+0.050f},V3{0,0,1},
                            V3{1,0,0},0.072f,0.060f,5,0.007f,0.006f,cast,lod);
                addCastRibs(carOpaque,{L.pulleyX+0.060f,alt.y-0.050f,alt.z},V3{0,-1,0},
                            V3{1,0,0},0.072f,0.060f,3,0.007f,0.006f,cast,lod);
                carOpaque.box({L.pulleyX+0.072f,alt.y,alt.z+0.052f},
                              {0.020f,0.016f,0.010f},dark);
                addBolt(carOpaque,{L.pulleyX+0.092f,alt.y-0.008f,alt.z+0.052f},
                        V3{1,0,0},0.0065f,0.007f,bronze,lod,steel);
                addGroovedPulley(carOpaque,alt,V3{1,0,0},L.alternatorPulleyRadius,0.026f,2,
                                 machined,lod,20);
                const V3 bracketRoot{L.x1-0.010f,-0.050f,engineOrigin.z+0.015f};
                const V3 bracketTip{L.pulleyX+0.038f,alt.y+0.018f,alt.z-0.022f};
                carOpaque.beam(bracketRoot,bracketTip,0.030f,0.026f,0.006f,cast);
                addGusset(carOpaque,bracketRoot+V3{-0.005f,0,0},
                          {0.0f,-0.050f,0.010f},{0.040f,0.0f,-0.035f},0.010f,cast);
                addBolt(carOpaque,bracketTip+V3{0,0.020f,0},V3{0,1,0},0.008f,0.008f,
                        steel,lod,machined);
                const V3 st=L.starterBody;
                carOpaque.cylinder({st.x-0.052f,st.y,st.z},{st.x+0.052f,st.y,st.z},
                                   0.040f,0.040f,accSegments,cast);
                carOpaque.cylinder({st.x+0.052f,st.y,st.z},{st.x+0.078f,st.y,st.z},
                                   0.020f,0.018f,lod.scaledSegments(16,8),iron);
                addRing(carOpaque,{st.x-0.050f,st.y,st.z},V3{1,0,0},0.022f,0.043f,0.008f,
                        lod.scaledSegments(24,12),machined);
                addBoltCircle(carOpaque,{st.x-0.054f,st.y,st.z},V3{-1,0,0},0.032f,3,
                              0.0055f,0.006f,steel,steel,lod);
                addCastRibs(carOpaque,{st.x,st.y-0.040f,st.z},V3{0,-1,0},V3{1,0,0},
                            0.076f,0.052f,4,0.007f,0.005f,cast,lod);
                carOpaque.cylinder({st.x-0.036f,st.y-0.046f,st.z+0.018f},
                                   {st.x+0.030f,st.y-0.046f,st.z+0.018f},
                                   0.021f,0.021f,lod.scaledSegments(14,8),iron);
                addBolt(carOpaque,{st.x+0.031f,st.y-0.046f,st.z+0.018f},V3{1,0,0},
                        0.008f,0.008f,bronze,lod,steel);
                carOpaque.beam({st.x+0.052f,st.y+0.020f,st.z},
                               {engineOrigin.x+minStation+0.004f,-0.078f,st.z},
                               0.028f,0.024f,0.005f,cast);
                addBolt(carOpaque,{st.x+0.052f,st.y+0.020f,st.z},V3{-1,0,0},0.007f,
                        0.007f,steel,lod,machined);
                addDriveBelt(carOpaque,L.pulleyX+0.002f,
                    {{{L.crankPulley.y,L.crankPulley.z},L.crankPulleyRadius+0.002f},
                     {{L.waterPumpPulley.y,L.waterPumpPulley.z},L.waterPumpPulleyRadius+0.001f},
                     {{L.alternatorPulley.y,L.alternatorPulley.z},L.alternatorPulleyRadius+0.001f}},
                    0.016f,0.006f,palette("rubber"),lod.scaledSegments(20,10));
            }
            for(int branch=0;branch<info.intakeBranches;++branch) {
                const float sign=info.intakeBranches==1?1.f:(branch==0?-1.f:1.f);
                const V3 throttle{engineOrigin.x+lengthX*0.5f,info.intakeBranches==1?0.f:sign*0.055f,plenumZ};
                const int throttleSides=lod.scaledSegments(24,12);
                carOpaque.cylinder(throttle,throttle+V3{0.055f,0,0},throatRadius,throatRadius,
                                   throttleSides,intakeMetal,false);
                addFlange(carOpaque,throttle+V3{0.003f,0,0},V3{1,0,0},
                          std::max(0.004f,throatRadius-0.002f),throatRadius+0.014f,
                          0.010f,intakeMetal,4,0.0055f,steel,machined,lod,
                          lod.scaledSegments(20,10),false);
                addRing(carOpaque,throttle+V3{0.053f,0,0},V3{1,0,0},
                        std::max(0.004f,throatRadius-0.001f),throatRadius+0.012f,
                        0.008f,lod.scaledSegments(20,10),intakeMetal);
                // Throttle actuator housing on the side of the neck.
                carOpaque.box({throttle.x+0.028f,throttle.y+sign*0.0f,
                               throttle.z+throatRadius+0.014f},
                              {0.022f,0.018f,0.010f},dark);
                addBolt(carOpaque,{throttle.x+0.050f,throttle.y,
                                   throttle.z+throatRadius+0.014f},V3{1,0,0},
                        0.0055f,0.006f,steel,lod,machined);
                const V3 hoseStart=throttle+V3{0.055f,0,0};
                const V3 hoseMid=throttle+V3{0.12f,sign*0.045f,0.015f};
                const V3 boxPort{engineOrigin.x+lengthX*0.5f+0.14f,sign*0.26f,plenumZ-0.07f};
                carOpaque.smoothTube({hoseStart,hoseMid,boxPort},airboxRadius,dark,
                                     lod.scaledSegments(20,10));
                const V3 hoseDir=unit(hoseMid-hoseStart);
                addPipeClamp(carOpaque,hoseStart+hoseDir*0.022f,hoseDir,airboxRadius,
                             0.012f,steel,steel,lod,true,lod.scaledSegments(18,10));
                const V3 boxDir=unit(boxPort-hoseMid);
                addPipeClamp(carOpaque,boxPort-boxDir*0.020f,boxDir,airboxRadius,
                             0.012f,steel,steel,lod,true,lod.scaledSegments(18,10));
                carOpaque.beam(boxPort,boxPort+V3{0,sign*0.18f,0},0.19f,0.10f,0.020f,dark);
                const V3 boxCenter=boxPort+V3{0,sign*0.090f,0};
                carOpaque.box({boxCenter.x,boxCenter.y,boxCenter.z+0.051f},
                              {0.078f,0.070f,0.006f},cast);
                for(float sx:{-1.f,1.f}) for(float sy:{-1.f,1.f})
                    addBolt(carOpaque,{boxCenter.x+sx*0.058f,boxCenter.y+sy*0.052f,
                                       boxCenter.z+0.057f},V3{0,0,1},0.006f,0.006f,
                            steel,lod,machined);
                addCastRibs(carOpaque,{boxCenter.x,boxCenter.y,boxCenter.z+0.058f},
                            V3{0,0,1},V3{0,1,0},0.120f,0.120f,4,0.008f,0.005f,
                            cast,lod);
                carOpaque.beam(boxPort+V3{0,sign*0.13f,-0.05f},
                    {boxPort.x,sign*pivotY(cfg),-0.23f},0.025f,0.025f,0.005f,intakeMetal);
                addBolt(carOpaque,{boxPort.x,sign*pivotY(cfg),-0.23f},V3{0,0,1},
                        0.008f,0.007f,steel,lod,machined);
            }
            // Fuel rails and individual injectors on the intake side of each
            // active bank. Inline engines use one rail for the single logical
            // bank, inline-six uses the configured two-bank split.
            for(int bank=0;bank<2;++bank) {
                int first=-1,last=-1;
                for(int i=0;i<info.count;++i) {
                    if(info.cylinderBank[i]!=bank) continue;
                    if(first<0||info.station[i]<info.station[first]) first=i;
                    if(last<0||info.station[i]>info.station[last]) last=i;
                }
                if(first<0) continue;
                const float rot=static_cast<float>(inlineLayout?0.0:info.bankAngleCyl[first]);
                const float sign=bank==0?-1.f:1.f;
                const V3 axis{0,std::sin(rot),std::cos(rot)};
                const V3 side{0,std::cos(rot),-std::sin(rot)};
                const V3 outward=side*sign;
                const float xStart=engineOrigin.x+static_cast<float>(info.station[first])-0.015f;
                const float xEnd=engineOrigin.x+static_cast<float>(info.station[last])+0.015f;
                const V3 baseStart{xStart,0,engineOrigin.z};
                const V3 baseEnd{xEnd,0,engineOrigin.z};
                const V3 railOffset=axis*(deck+0.055f)-outward*(bore*0.90f);
                const V3 railA=baseStart+railOffset;
                const V3 railB=baseEnd+railOffset;
                carOpaque.beam(railA,railB,0.020f,0.020f,0.005f,steel);
                for(std::size_t endIndex=0;endIndex<2;++endIndex) {
                    const V3 end=endIndex==0?railA:railB;
                    const V3 endAxis{endIndex==0?-1.0f:1.0f,0,0};
                    addRing(carOpaque,end,V3{1,0,0},0.004f,0.012f,0.010f,
                            lod.scaledSegments(12,6),palette("bronze"));
                    addBolt(carOpaque,end,endAxis,0.0065f,0.006f,
                            steel,lod,machined);
                }
                for(int i=0;i<info.count;++i) {
                    if(info.cylinderBank[i]!=bank) continue;
                    const V3 base{engineOrigin.x+static_cast<float>(info.station[i]),
                                  0,engineOrigin.z};
                    const V3 railPoint{base.x,railA.y,railA.z};
                    const V3 headPoint=base+axis*(deck+0.040f)-outward*(bore*0.70f);
                    const V3 injectorDir=unit(headPoint-railPoint);
                    carOpaque.cylinder(railPoint-injectorDir*0.004f,headPoint,
                                       0.0072f,0.0048f,lod.scaledSegments(10,6),steel);
                    addRing(carOpaque,railPoint+injectorDir*0.004f,injectorDir,
                            0.0048f,0.0092f,0.006f,lod.scaledSegments(10,6),
                            palette("bronze"));
                    carOpaque.box(railPoint+axis*0.010f,
                                  {0.007f,0.006f,0.006f},dark);
                }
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
                                   headerRadius+0.010f,headerRadius+0.010f,
                                   lod.scaledSegments(24,12),exhaustMetal);
                addRing(carOpaque,port-outward*0.011f,outward,headerRadius+0.0015f,
                        headerRadius+0.020f,0.010f,lod.scaledSegments(16,8),exhaustMetal);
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
                    // Primary collector-entry weld collar and heat-wrap sleeve
                    // sit on the straight lane segment ahead of the collector face.
                    addWeldCollar(carOpaque,{inletX+0.004f,laneY,laneZ},V3{1,0,0},
                                  headerRadius,0.008f,exhaustMetal,lod,16);
                    addWeldCollar(carOpaque,{inletX+0.016f,laneY,laneZ},V3{1,0,0},
                                  headerRadius,0.013f,exhaustHeat,lod,16);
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
                const Color bronzeMetal=palette("bronze");
                const Color fastenerSteel=palette("steel");
                const Color casting=palette("cast_aluminium");
                const Color harnessRubber=palette("rubber");
                // Collector inlet flange ears with paired bolts around the
                // stadium-shaped face. Collector dimensions and primary routes
                // are unchanged; the ears sit outside the outer wall.
                {
                    const float flangeX=collectorIn.x+0.004f;
                    const float tabSeatX=flangeX+0.007f;
                    const float span=std::max(0.020f,halfSpread);
                    const std::array<std::pair<float,float>,6> tabs{{
                        {collectorIn.y+0.70f*span,collectorIn.z+inletRadius+0.010f},
                        {collectorIn.y+0.70f*span,collectorIn.z-inletRadius-0.010f},
                        {collectorIn.y-0.70f*span,collectorIn.z+inletRadius+0.010f},
                        {collectorIn.y-0.70f*span,collectorIn.z-inletRadius-0.010f},
                        {collectorIn.y+span+inletRadius+0.009f,collectorIn.z},
                        {collectorIn.y-span-inletRadius-0.009f,collectorIn.z}}};
                    for(const auto& tab:tabs) {
                        carOpaque.box({flangeX,tab.first,tab.second},
                                      {0.007f,0.016f,0.016f},casting);
                        addBolt(carOpaque,{tabSeatX,tab.first,tab.second},V3{1,0,0},
                                0.0075f,0.0095f,fastenerSteel,lod,machined);
                    }
                }
                const auto addHangerBushing=[&](float x) {
                    addRing(carOpaque,{x,sign*0.438f,-0.23f},V3{0,1,0},0.0075f,0.019f,
                            0.022f,lod.scaledSegments(14,8),harnessRubber);
                    addBolt(carOpaque,{x,sign*0.45f,-0.23f},V3{0,sign,0},0.0075f,0.008f,
                            fastenerSteel,lod,machined);
                };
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
                addFlange(carOpaque,collectorOut-V3{0.034f,0,0},V3{-1,0,0},
                          std::max(0.004f,tailRadius-0.002f),tailRadius+0.020f,0.012f,
                          exhaustMetal,4,0.0055f,steel,machined,lod,
                          lod.scaledSegments(18,10),true);
                addPipeClamp(carOpaque,p2,unit(p3-p1),tailRadius,0.014f,steel,steel,
                             lod,true,lod.scaledSegments(20,10));
                addPipeClamp(carOpaque,p1,unit(p2-p1),tailRadius,0.012f,steel,steel,
                             lod,true,lod.scaledSegments(18,10));
                // Tail hanger arm with rubber isolator bushing at the frame end.
                carOpaque.beam({p2.x,sign*(0.30f+tailRadius),-0.20f},
                               {p2.x,sign*0.45f,-0.23f},0.021f,0.020f,0.004f,casting);
                addHangerBushing(p2.x);
                // Upstream lambda sensor bung, plug and clipped harness on the
                // tail section just behind the collector outlet.
                {
                    const V3 o2Dir{0.0f,sign,0.0f};
                    const V3 o2Base{collectorOut.x-0.022f,
                                    collectorOut.y+sign*tailRadius*0.90f,
                                    collectorOut.z};
                    carOpaque.cylinder(o2Base,o2Base+o2Dir*0.018f,0.0085f,0.0085f,
                                       lod.scaledSegments(12,6),bronzeMetal);
                    addBolt(carOpaque,o2Base+o2Dir*0.018f,o2Dir,0.0095f,0.008f,
                            fastenerSteel,lod,bronzeMetal);
                    const V3 cableStart=o2Base+o2Dir*0.030f;
                    const V3 cableMid=cableStart+o2Dir*0.030f+V3{-0.010f,0,0.030f};
                    const V3 cableEnd=cableMid+o2Dir*0.030f+V3{-0.010f,0,0.035f};
                    carOpaque.tube({cableStart,cableMid,cableEnd},0.0042f,harnessRubber,
                                   lod.scaledSegments(10,5),false);
                    carOpaque.box(cableEnd+o2Dir*0.010f,{0.012f,0.008f,0.010f},dark);
                    addRing(carOpaque,cableEnd+o2Dir*0.002f,o2Dir,0.0045f,0.0085f,
                            0.008f,lod.scaledSegments(10,5),fastenerSteel);
                }
                rearTail[bank]=p2;
                const V3 resonatorDir=unit(V3{-0.70f,-sign*0.55f,0.45f});
                const V3 resonatorEnd=p2+resonatorDir*static_cast<float>(info.resonatorLength);
                const float branchRadius=static_cast<float>(info.resonatorDiameter*0.5+0.0015);
                carOpaque.cylinder(p2,resonatorEnd,branchRadius,branchRadius,
                                   lod.scaledSegments(16,8),exhaustHeat);
                if(info.resonatorLength>0.001f) {
                    addWeldCollar(carOpaque,p2+resonatorDir*0.010f,resonatorDir,branchRadius,
                                  0.011f,exhaustMetal,lod,16);
                    addPipeClamp(carOpaque,p2+resonatorDir*0.035f,resonatorDir,branchRadius,
                                 0.010f,fastenerSteel,fastenerSteel,lod,true,
                                 lod.scaledSegments(12,8));
                    carOpaque.cylinder(resonatorEnd-resonatorDir*0.004f,
                                       resonatorEnd+resonatorDir*0.006f,
                                       branchRadius*0.80f,branchRadius*0.55f,
                                       lod.scaledSegments(12,6),casting);
                    addRing(carOpaque,resonatorEnd-resonatorDir*0.005f,resonatorDir,
                            branchRadius*0.55f,branchRadius*0.95f,0.008f,
                            lod.scaledSegments(16,8),exhaustMetal);
                    addBolt(carOpaque,resonatorEnd+resonatorDir*0.006f,resonatorDir,
                            0.0055f,0.006f,fastenerSteel,lod,casting);
                }
                if(mufflerLength>0.001f) {
                    const float taper=std::min(0.018f,mufflerLength*0.2f);
                    const int mufflerSides=lod.scaledSegments(32,14);
                    carOpaque.cylinder(p3+V3{taper,0,0},p3-V3{taper,0,0},
                                       tailRadius,mufflerRadius,
                                       lod.scaledSegments(28,14),exhaustHeat);
                    carOpaque.cylinder(p3-V3{taper,0,0},{end+taper,sign*0.27f,-0.19f},
                                       mufflerRadius,mufflerRadius,mufflerSides,exhaustHeat);
                    carOpaque.cylinder({end+taper,sign*0.27f,-0.19f},{end,sign*0.27f,-0.19f},
                                       mufflerRadius,mufflerRadius*0.65f,
                                       lod.scaledSegments(28,14),exhaustHeat);
                    addWeldCollar(carOpaque,{p3.x-taper-0.012f,sign*0.27f,-0.19f},
                                  V3{1,0,0},mufflerRadius,0.012f,exhaustMetal,lod,32);
                    addWeldCollar(carOpaque,{end+taper+0.012f,sign*0.27f,-0.19f},
                                  V3{1,0,0},mufflerRadius,0.012f,exhaustMetal,lod,32);
                    addFlange(carOpaque,{p3.x+0.020f,sign*0.27f,-0.19f},V3{-1,0,0},
                              std::max(0.004f,tailRadius-0.002f),tailRadius+0.018f,
                              0.010f,exhaustMetal,4,0.0055f,steel,machined,lod,
                              lod.scaledSegments(18,10),true);
                    const float inset=std::min(0.04f,mufflerLength*0.25f);
                    for(float x:{start-inset,end+inset}) {
                        const float strap=std::min(0.008f,mufflerLength*0.1f);
                        carOpaque.cylinder({x-strap,sign*0.27f,-0.19f},{x+strap,sign*0.27f,-0.19f},
                                           mufflerRadius+0.002f,mufflerRadius+0.002f,
                                           lod.scaledSegments(28,14),intakeMetal,false);
                        carOpaque.beam({x,sign*(0.27f+mufflerRadius),-0.19f},{x,sign*0.45f,-0.23f},
                                       0.023f,0.022f,0.004f,intakeMetal);
                        addBolt(carOpaque,{x,sign*(0.27f+mufflerRadius+0.004f),-0.19f},
                                {0,sign,0},0.008f,0.007f,steel,lod,steel);
                        addHangerBushing(x);
                    }
                }
                // Two visual outlets per collector preserve the combined tail flow area.
                const float tipRadius=static_cast<float>(info.tailDiameter*0.5/std::sqrt(2.0))+0.0015f;
                for(float dy:{-tipRadius,tipRadius}) {
                    const V3 mouth{end-0.15f,sign*0.27f+dy,-0.19f};
                    const V3 stem{end,sign*0.27f+dy,-0.19f};
                    const int tipSides=lod.scaledSegments(24,12);
                    carOpaque.cylinder(stem,mouth,tipRadius,tipRadius,tipSides,chrome,false);
                    carOpaque.cylinder(mouth,mouth-V3{0.005f,0,0},tipRadius,tipRadius-0.003f,tipSides,chrome,false);
                    carOpaque.cylinder(mouth-V3{0.005f,0,0},mouth+V3{0.07f,0,0},tipRadius-0.003f,tipRadius-0.004f,tipSides,dark,false);
                    // Rolled hollow tip lip around the outlet mouth.
                    addRing(carOpaque,mouth-V3{0.004f,0,0},V3{1,0,0},
                            std::max(0.002f,tipRadius-0.0025f),tipRadius+0.0045f,0.009f,
                            lod.scaledSegments(24,10),chrome);
                    addPipeClamp(carOpaque,{end-0.045f,sign*0.27f+dy,-0.19f},V3{-1,0,0},
                                 tipRadius,0.012f,steel,steel,lod,true,
                                 lod.scaledSegments(16,10));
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
        // Rear transaxle, front final drive and forward shaft, with cast ribs, split-case
        // fasteners, covers, oil filter/cooler lines, clutch hardware and flange joints.
        {
            const Color cast=palette("cast_aluminium");
            const Color steel=palette("steel");
            const Color machined=palette("aluminium");
            const Color iron=palette("cast_iron");
            const Color bronze=palette("bronze");
            const Color rubber=palette("rubber");
            const V3 rear=axleDifferential(1, cfg), front=axleDifferential(0, cfg);
            const bool frontDriven = info.layout != DriveLayout::rearWheelDrive;
            const bool rearDriven = info.layout != DriveLayout::frontWheelDrive;
            const V3 bell=rear+V3{0.20f,0,0.04f};
            carOpaque.cylinder(bell+V3{0.060f,0,0},bell-V3{0.09f,0,0},0.142f,0.105f,36,cast,false);
            carOpaque.cylinder(bell+V3{0.060f,0,0},bell+V3{0.045f,0,0},0.148f,0.148f,36,steel,false);
            // Bellhousing cast ribs and clutch release hardware.
            {
                const int bellRibs=lod.scaledCount(8,4);
                for(int k=0;k<bellRibs;++k) {
                    const float a=6.283185307f*static_cast<float>(k)/
                        static_cast<float>(bellRibs)+0.3927f;
                    const V3 radial{0.0f,std::cos(a),std::sin(a)};
                    const V3 tangent{-0.0f,-std::sin(a),std::cos(a)};
                    carOpaque.box({bell.x-0.020f,radial.y*0.129f,radial.z*0.129f},
                                  {0.013f,0.006f,0.044f},cast,
                                  orientedBasis(radial,tangent,V3{1,0,0}));
                }
                const V3 leverPivot{bell.x-0.020f,0.138f,bell.z-0.060f};
                const V3 slave{bell.x-0.020f,0.152f,bell.z-0.012f};
                carOpaque.cylinder(slave-V3{0.030f,0,0},slave+V3{0.026f,0,0},
                                   0.014f,0.014f,lod.scaledSegments(14,7),cast);
                addRing(carOpaque,slave+V3{0.026f,0,0},V3{1,0,0},0.006f,0.017f,0.006f,
                        lod.scaledSegments(14,7),machined);
                carOpaque.cylinder(slave+V3{0.026f,0,0},leverPivot+V3{0.030f,0,0},
                                   0.0055f,0.0055f,lod.scaledSegments(10,5),steel);
                carOpaque.beam(leverPivot+V3{0.026f,0,0},leverPivot+V3{0.0f,0,0},
                               0.018f,0.016f,0.004f,machined);
                addBolt(carOpaque,leverPivot+V3{0.0f,0,0},V3{1,0,0},0.008f,0.008f,
                        steel,lod,machined);
                carOpaque.beam(slave+V3{0,0,-0.012f},
                               {slave.x,0.118f,slave.z-0.012f},0.022f,0.020f,0.004f,cast);
                const V3 hoseA=slave+V3{0.012f,0.008f,0.012f};
                const V3 hoseB={slave.x-0.040f,0.162f,bell.z+0.060f};
                const V3 hoseC={rear.x+0.050f,0.138f,rear.z+0.080f};
                carOpaque.tube({hoseA,hoseB,hoseC},0.0045f,rubber,
                               lod.scaledSegments(10,5),false);
                addPipeClamp(carOpaque,hoseC,V3{1,0,0},0.0045f,0.009f,steel,steel,lod,
                             true,lod.scaledSegments(10,5));
                carOpaque.box({bell.x-0.005f,0.0f,bell.z-0.132f},
                              {0.040f,0.030f,0.004f},iron);
                for(float dx:{-0.026f,0.026f})
                    addBolt(carOpaque,{bell.x-0.005f+dx,0.0f,bell.z-0.136f},V3{0,0,-1},
                            0.007f,0.007f,steel,lod,machined);
            }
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
            // Split-case flange seam bolts along the gearbox casing top, sides and bottom.
            {
                const float seamX=rear.x-0.25f;
                const float topZ=rear.z+0.035f+0.1185f;
                const float bottomZ=rear.z+0.035f-0.1185f;
                addBoltRow(carOpaque,{seamX,-0.100f,topZ},{seamX,0.100f,topZ},V3{0,0,1},
                           6,0.0065f,0.0065f,steel,machined,lod);
                for(float signY:{-1.f,1.f}) {
                    addBoltRow(carOpaque,{seamX,signY*0.1285f,rear.z-0.060f},
                               {seamX,signY*0.1285f,rear.z+0.120f},V3{0,signY,0},
                               5,0.0065f,0.006f,steel,machined,lod);
                }
                addBoltRow(carOpaque,{seamX,-0.090f,bottomZ},{seamX,0.090f,bottomZ},V3{0,0,-1},
                           4,0.006f,0.006f,steel,machined,lod);
            }
            // Gearbox tail end cover with gasket seam, boss, bolt circle, radial ribs,
            // fill plug and drain plug.
            {
                const float coverX=rear.x-0.377f;
                carOpaque.beam(rear+V3{-0.388f,0,0.035f},rear+V3{-0.368f,0,0.035f},
                               0.212f,0.192f,0.028f,cast);
                carOpaque.beam(rear+V3{-0.371f,0,0.035f},rear+V3{-0.367f,0,0.035f},
                               0.206f,0.186f,0.026f,iron);
                const int coverSides=lod.scaledSegments(20,10);
                addRing(carOpaque,{coverX-0.005f,0,rear.z+0.035f},V3{-1,0,0},
                        0.026f,0.052f,0.012f,coverSides,machined);
                addBoltCircle(carOpaque,{coverX-0.011f,0,rear.z+0.035f},V3{-1,0,0},
                              0.040f,5,0.0065f,0.0065f,steel,machined,lod);
                const int coverRibs=lod.scaledCount(4,2);
                for(int k=0;k<coverRibs;++k) {
                    const float a=6.283185307f*static_cast<float>(k)/
                        static_cast<float>(coverRibs)+0.7854f;
                    const V3 radial{0.0f,std::cos(a),std::sin(a)};
                    const V3 tangent{0.0f,-std::sin(a),std::cos(a)};
                    const V3 center{coverX-0.006f,radial.y*0.072f,
                                    rear.z+0.035f+radial.z*0.072f};
                    carOpaque.box(center,{0.006f,0.006f,0.018f},cast,
                                  orientedBasis(V3{1,0,0},radial,tangent));
                }
                carOpaque.cylinder({coverX-0.004f,0.038f,rear.z+0.108f},
                                   {coverX-0.016f,0.038f,rear.z+0.108f},
                                   0.012f,0.011f,lod.scaledSegments(12,6),cast);
                addBolt(carOpaque,{coverX-0.016f,0.038f,rear.z+0.108f},V3{-1,0,0},
                        0.0095f,0.008f,bronze,lod,machined);
                const float bottomZ=rear.z-0.083f;
                carOpaque.cylinder({rear.x-0.060f,-0.040f,bottomZ},
                                   {rear.x-0.060f,-0.040f,bottomZ-0.012f},
                                   0.011f,0.010f,lod.scaledSegments(12,6),cast);
                addBolt(carOpaque,{rear.x-0.060f,-0.040f,bottomZ-0.012f},V3{0,0,-1},
                        0.0095f,0.008f,bronze,lod,machined);
            }
            // Side-mounted oil filter/cooler canister with mounting band, bracket and
            // two clamped cooler lines rising to casing fittings.
            {
                const V3 filterPos{rear.x-0.080f,0.185f,rear.z-0.035f};
                const float filterR=0.038f;
                const int filterSides=lod.scaledSegments(20,10);
                carOpaque.cylinder(filterPos-V3{0.055f,0,0},filterPos+V3{0.055f,0,0},
                                   filterR,filterR,filterSides,cast);
                addRing(carOpaque,filterPos+V3{0.058f,0,0},V3{1,0,0},0.010f,
                        filterR+0.005f,0.010f,lod.scaledSegments(18,9),steel);
                addRing(carOpaque,filterPos-V3{0.058f,0,0},V3{-1,0,0},0.010f,
                        filterR+0.003f,0.008f,lod.scaledSegments(18,9),iron);
                addBolt(carOpaque,filterPos+V3{0.063f,0,0},V3{1,0,0},0.011f,0.008f,
                        steel,lod,machined);
                addRing(carOpaque,filterPos,V3{1,0,0},filterR-0.0005f,filterR+0.0045f,
                        0.016f,lod.scaledSegments(18,9),cast);
                carOpaque.beam({rear.x-0.080f,0.125f,rear.z-0.035f},
                               {rear.x-0.080f,0.152f,rear.z-0.035f},
                               0.034f,0.028f,0.006f,cast);
                addBolt(carOpaque,{rear.x-0.080f,0.142f,rear.z-0.035f+0.018f},V3{0,0,1},
                        0.007f,0.007f,steel,lod,machined);
                const V3 lineA{filterPos.x+0.018f,filterPos.y,filterPos.z+filterR*0.86f};
                const V3 lineB{filterPos.x+0.020f,0.158f,rear.z+0.030f};
                const V3 lineC{rear.x-0.030f,0.125f,rear.z+0.015f};
                carOpaque.tube({lineA,lineB,lineC},0.0055f,rubber,
                               lod.scaledSegments(10,5),false);
                addPipeClamp(carOpaque,lineB,V3{1,0,0},0.0055f,0.009f,steel,steel,lod,
                             true,lod.scaledSegments(10,5));
                carOpaque.cylinder(lineC,lineC+V3{-0.012f,0.010f,0.0f},0.010f,0.009f,
                                   lod.scaledSegments(10,5),bronze);
                const V3 lineD{filterPos.x+0.018f,filterPos.y,filterPos.z-filterR*0.86f};
                const V3 lineE{filterPos.x+0.020f,0.158f,rear.z-0.055f};
                const V3 lineF{rear.x-0.035f,0.125f,rear.z-0.070f};
                carOpaque.tube({lineD,lineE,lineF},0.0055f,rubber,
                               lod.scaledSegments(10,5),false);
                addPipeClamp(carOpaque,lineE,V3{1,0,0},0.0055f,0.009f,steel,steel,lod,
                             true,lod.scaledSegments(10,5));
                carOpaque.cylinder(lineF,lineF+V3{-0.012f,0.010f,0.0f},0.010f,0.009f,
                                   lod.scaledSegments(10,5),bronze);
            }
            // Lower transaxle torque reaction brace tying the casing cover to the
            // rear cradle cross-braces through rubber bushings.
            {
                const V3 braceTop{rear.x-0.100f,0.0f,rear.z-0.075f};
                const V3 braceBottom{rear.x-0.200f,0.0f,-0.224f};
                carOpaque.beam(braceTop,braceBottom,0.028f,0.026f,0.007f,cast);
                const int bushSides=lod.scaledSegments(16,8);
                for(const V3& node:{braceTop,braceBottom}) {
                    addRing(carOpaque,node,V3{0,1,0},0.012f,0.026f,0.042f,
                            bushSides,rubber);
                    addBolt(carOpaque,node+V3{0,0.024f,0},V3{0,1,0},0.010f,0.008f,
                            steel,lod,machined);
                }
            }
            // Axial cooling ribs on the differential/transaxle casings.
            addCastRibs(carOpaque,{rear.x-0.31f,0,rear.z+0.126f},V3{0,0,1},V3{1,0,0},
                        0.11f,0.16f,3,0.010f,0.012f,cast,lod);
            addCastRibs(carOpaque,{rear.x-0.31f,0,rear.z},V3{0,-1,0},V3{1,0,0},
                        0.11f,0.14f,3,0.010f,0.011f,cast,lod);
            // Rear differential cover, drain plug, ribs and bolts.
            if(rearDriven) {
                carOpaque.box({rear.x-0.100f,0.0f,rear.z-0.086f},
                              {0.075f,0.085f,0.008f},cast);
                carOpaque.box({rear.x-0.100f,0.0f,rear.z-0.079f},
                              {0.069f,0.079f,0.004f},iron);
                addCastRibs(carOpaque,{rear.x-0.100f,0.0f,rear.z-0.095f},V3{0,0,-1},
                            V3{1,0,0},0.110f,0.120f,3,0.008f,0.006f,cast,lod);
                for(float sx:{-0.056f,0.056f}) for(float sy:{-0.064f,0.064f})
                    addBolt(carOpaque,{rear.x-0.100f+sx,sy,rear.z-0.095f},V3{0,0,-1},
                            0.0065f,0.006f,steel,lod,machined);
                carOpaque.cylinder({rear.x-0.100f,0.024f,rear.z-0.095f},
                                   {rear.x-0.100f,0.024f,rear.z-0.106f},
                                   0.010f,0.009f,lod.scaledSegments(12,6),cast);
                addBolt(carOpaque,{rear.x-0.100f,0.024f,rear.z-0.106f},V3{0,0,-1},
                        0.0085f,0.008f,bronze,lod,machined);
            }
            for(int axle=0;axle<2;++axle) {
                if((axle==0&&!frontDriven)||(axle==1&&!rearDriven)) continue;
                const V3 diff=axle==0?front:rear;
                carOpaque.cylinder(diff-V3{0,0.12f,0},diff+V3{0,0.12f,0},0.092f,0.092f,
                                   lod.scaledSegments(20,10),cast);
                for(float sign:{-1.f,1.f}) {
                    carOpaque.cylinder(diff+V3{0,sign*0.10f,0},diff+V3{0,sign*0.16f,0},
                                       0.055f,0.040f,lod.scaledSegments(16,8),steel);
                    addFlange(carOpaque,diff+V3{0,sign*0.105f,0},{0,sign,0},0.020f,0.060f,
                              0.012f,cast,4,0.006f,steel,machined,lod,16,true);
                    addRing(carOpaque,diff+V3{0,sign*0.146f,0},V3{0,sign,0},
                            0.038f,0.050f,0.010f,lod.scaledSegments(16,8),machined);
                    carOpaque.box({diff.x,diff.y+sign*0.120f,diff.z+0.076f},
                                  {0.028f,0.010f,0.016f},cast);
                    for(float dx:{-0.018f,0.018f})
                        addBolt(carOpaque,{diff.x+dx,diff.y+sign*0.130f,diff.z+0.076f},
                                V3{0,sign,0},0.0075f,0.007f,steel,lod,machined);
                }
                // Cast ribs across the differential housing crown.
                addCastRibs(carOpaque,{diff.x,diff.y,diff.z+0.093f},V3{0,0,1},V3{1,0,0},
                            0.140f,0.130f,3,0.009f,0.010f,cast,lod);
            }
            carOpaque.beam(front-V3{0.15f,0,0},front+V3{0.11f,0,0},0.13f,0.15f,0.025f,cast);
            addCastRibs(carOpaque,{front.x-0.02f,0,front.z+0.095f},V3{0,0,1},V3{1,0,0},
                        0.21f,0.085f,3,0.010f,0.011f,cast,lod);
            if(frontDriven) {
                // Front final drive rear cover with gasket seam, boss, bolt circle,
                // ribs and fill plug.
                const float coverX=front.x-0.158f;
                carOpaque.beam({front.x-0.172f,0,front.z},{front.x-0.150f,0,front.z},
                               0.142f,0.162f,0.022f,cast);
                carOpaque.beam({front.x-0.157f,0,front.z},{front.x-0.151f,0,front.z},
                               0.136f,0.156f,0.020f,iron);
                const int coverSides=lod.scaledSegments(18,9);
                addRing(carOpaque,{coverX-0.014f,0,front.z},V3{-1,0,0},0.020f,0.042f,
                        0.010f,coverSides,machined);
                addBoltCircle(carOpaque,{coverX-0.019f,0,front.z},V3{-1,0,0},0.032f,5,
                              0.006f,0.006f,steel,machined,lod);
                addCastRibs(carOpaque,{coverX-0.015f,0.0f,front.z},V3{-1,0,0},V3{0,0,1},
                            0.095f,0.080f,3,0.008f,0.006f,cast,lod);
                carOpaque.cylinder({front.x-0.025f,0.028f,front.z+0.074f},
                                   {front.x-0.025f,0.028f,front.z+0.086f},
                                   0.011f,0.010f,lod.scaledSegments(12,6),cast);
                addBolt(carOpaque,{front.x-0.025f,0.028f,front.z+0.086f},V3{0,0,1},
                        0.009f,0.008f,bronze,lod,machined);
            }
            carOpaque.cylinder(front+V3{0.12f,-0.34f,-0.04f},front+V3{0.12f,0.34f,-0.04f},0.026f,0.026f,16,steel);
            carOpaque.cylinder(rear+V3{-0.11f,-0.34f,-0.04f},rear+V3{-0.11f,0.34f,-0.04f},0.018f,0.018f,14,cast);
            const V3 a=rear+V3{0.08f,0.16f,-0.08f}, b{rear.x+0.88f,0.16f,-0.20f},
                     c{rear.x+1.12f,0,-0.20f}, d=front+V3{-0.10f,0,-0.04f};
            if(info.layout!=DriveLayout::rearWheelDrive) {
                const int shaftSides=lod.scaledSegments(16,8);
                for(auto pair:{std::pair{a,b},std::pair{b,c},std::pair{c,d}})
                    carOpaque.cylinder(pair.first,pair.second,0.025f,0.025f,shaftSides,steel);
                for(V3 joint:{a,b,c,d}) carOpaque.sphere(joint,0.036f,cast,12,7);
                // Bolted propshaft flange joints at the gearbox and front final drive.
                addFlange(carOpaque,a,unit(b-a),0.022f,0.052f,0.012f,iron,4,0.007f,steel,machined,lod,16,true);
                addFlange(carOpaque,d,unit(d-c),0.020f,0.050f,0.012f,iron,4,0.007f,steel,machined,lod,16,true);
                // U-joint cross spiders, bearing caps and retaining bolts at the
                // offset rear joint and the centre joint.
                for(const V3& joint:{b,c}) {
                    const int spiderSides=lod.scaledSegments(12,6);
                    carOpaque.cylinder(joint-V3{0,0.040f,0},joint+V3{0,0.040f,0},
                                       0.0105f,0.0105f,spiderSides,steel);
                    carOpaque.cylinder(joint-V3{0,0,0.040f},joint+V3{0,0,0.040f},
                                       0.0105f,0.0105f,spiderSides,steel);
                    for(float sign:{-1.f,1.f}) {
                        addBolt(carOpaque,joint+V3{0,sign*0.040f,0},V3{0,sign,0},
                                0.0105f,0.0075f,steel,lod,{},false);
                        addBolt(carOpaque,joint+V3{0,0,sign*0.040f},V3{0,0,sign},
                                0.0105f,0.0075f,steel,lod,{},false);
                    }
                }
                // Splined slip-joint sleeve on the intermediate shaft.
                addThreadedCollar(carOpaque,(b+c)*0.5f,unit(c-b),0.0255f,0.062f,0.0025f,
                                  4,steel,lod,12);
                // Rubber-insulated centre support bearing with bracket ears bolted
                // to the floor tunnel underside.
                const V3 shaftAxis=unit(d-c);
                const int bearingSides=lod.scaledSegments(18,9);
                addRing(carOpaque,c,shaftAxis,0.030f,0.044f,0.034f,bearingSides,rubber);
                addRing(carOpaque,c,shaftAxis,0.044f,0.052f,0.018f,bearingSides,cast);
                for(float sign:{-1.f,1.f}) {
                    carOpaque.beam({c.x,sign*0.050f,c.z},{c.x,sign*0.095f,-0.212f},
                                   0.028f,0.016f,0.004f,cast);
                    addBolt(carOpaque,{c.x,sign*0.095f,-0.212f},V3{0,0,-1},0.0075f,0.007f,
                            steel,lod,machined);
                }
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
            const Color castAli = palette("cast_aluminium");
            const Color bronze = palette("bronze");
            const Color rubber = palette("rubber");
            const Color padIron = palette("cast_iron");
            const Color slotDark = palette("carbon_fibre");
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
            const int rimSides = lod.scaledSegments(48, 16);
            // Rim barrel with bead-seat steps and outer flange lips.
            const std::vector<std::pair<float, float>> rimProfile = {
                {radius * 0.612f, -width * 0.414f}, {radius * 0.648f, -width * 0.436f},
                {radius * 0.710f, -width * 0.480f}, {radius * 0.710f, width * 0.480f},
                {radius * 0.648f, width * 0.436f}, {radius * 0.612f, width * 0.414f},
            };
            wheel.revolveY(rimProfile, rimSides, rim);
            wheel.cylinder({0, -width * 0.34f, 0}, {0, width * 0.34f, 0}, radius * 0.63f,
                           radius * 0.63f, lod.scaledSegments(30, 12), rimDark, false);
            for (float faceSign : {-1.0f, 1.0f}) {
                const std::vector<std::pair<float, float>> faceProfile = {
                    {radius * 0.610f, faceSign * width * 0.415f},
                    {radius * 0.642f, faceSign * width * 0.438f},
                    {radius * 0.710f, faceSign * width * 0.476f},
                    {radius * 0.688f, faceSign * width * 0.486f},
                    {radius * 0.612f, faceSign * width * 0.486f},
                    {radius * 0.578f, faceSign * width * 0.452f},
                    {radius * 0.552f, faceSign * width * 0.412f},
                };
                std::vector<std::pair<float, float>> face = faceProfile;
                if (faceSign < 0.0f) std::reverse(face.begin(), face.end());
                wheel.revolveY(face, rimSides, rim);
                for (int spoke = 0; spoke < 5; ++spoke) {
                    const float baseAngle = 6.2831853f * spoke / 5.0f;
                    for (float offset : {-0.115f, 0.115f}) {
                        const float a = baseAngle + offset;
                        const V3 spokeCenter{std::sin(a) * radius * 0.34f, faceSign * width * 0.425f,
                                             std::cos(a) * radius * 0.34f};
                        const V3 d{std::sin(a),0,std::cos(a)};
                        wheel.beam(spokeCenter-d*radius*0.24f,spokeCenter+d*radius*0.32f,0.033f,0.028f,0.006f,rim);
                        // Raised tapered rib shaping each split spoke face.
                        const V3 ribOffset{0.0f, faceSign * 0.013f, 0.0f};
                        wheel.beam(spokeCenter+ribOffset-d*radius*0.21f,
                                   spokeCenter+ribOffset+d*radius*0.31f,
                                   0.014f,0.012f,0.003f,castAli);
                    }
                    // Spoke-root button bolt at the rim lip.
                    const float rootA = 6.2831853f * static_cast<float>(spoke) / 5.0f;
                    const V3 rootSeat{std::sin(rootA) * radius * 0.590f,
                                      faceSign * width * 0.486f,
                                      std::cos(rootA) * radius * 0.590f};
                    addBolt(wheel, rootSeat, V3{0, faceSign, 0}, 0.0075f, 0.006f,
                            boltColor, lod, {}, false);
                }
                const int hubSides = lod.scaledSegments(24, 12);
                wheel.cylinder({0, faceSign * width * 0.39f, 0}, {0, faceSign * width * 0.46f, 0},
                               radius * 0.19f, radius * 0.16f, hubSides, rimDark);
                wheel.cylinder({0, faceSign * width * 0.46f, 0}, {0, faceSign * width * 0.50f, 0},
                               radius * 0.09f, radius * 0.07f, lod.scaledSegments(20, 10), hubNut);
                const int studSides = lod.scaledSegments(8, 5);
                for (int lug = 0; lug < 5; ++lug) {
                    const float a = 6.2831853f * lug / 5.0f;
                    const V3 lugCenter{std::sin(a) * radius * 0.135f, faceSign * width * 0.475f,
                                       std::cos(a) * radius * 0.135f};
                    addBolt(wheel, lugCenter, V3{0, faceSign, 0}, 0.0105f, 0.012f,
                            hubNut, lod, boltColor);
                    // Wheel stud protruding slightly through the lug nut.
                    wheel.cylinder({lugCenter.x, faceSign * (std::abs(lugCenter.y) - 0.004f), lugCenter.z},
                                   {lugCenter.x, faceSign * (std::abs(lugCenter.y) + 0.017f), lugCenter.z},
                                   0.0042f, 0.0042f, studSides, boltColor, true);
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
            // Valve stem on the drop-centre barrel of each wheel face.
            {
                const int valveSides = lod.scaledSegments(8, 5);
                const float a = 0.42f;
                const V3 radial{std::cos(a), 0.0f, std::sin(a)};
                for (float faceSign : {-1.0f, 1.0f}) {
                    const V3 valveBase = radial * (radius * 0.628f)
                        + V3{0.0f, faceSign * width * 0.392f, 0.0f};
                    const V3 valveInner = valveBase - radial * (radius * 0.036f);
                    wheel.cylinder(valveBase, valveInner, 0.0060f, 0.0050f,
                                   valveSides, rubber, true);
                    wheel.cylinder(valveInner, valveInner - radial * (radius * 0.012f),
                                   0.0046f, 0.0040f, valveSides, hubNut, true);
                }
            }
            addVentedRotor(wheel,{0,0,0},V3{0,1,0},radius*0.22f,radius*0.55f,
                           0.016f,0.008f,20,disc,lod,64);
            wheel.cylinder({0,-0.024f,0},{0,0.024f,0},radius*0.24f,radius*0.24f,
                           lod.scaledSegments(32,16),rimDark);
            // Rotor hat flange, hat fasteners and slotted/drilled rotor-face detail.
            for (float faceSign : {-1.0f, 1.0f}) {
                addRing(wheel,{0,faceSign*0.026f,0},V3{0,faceSign,0},radius*0.19f,
                        radius*0.30f,0.008f,lod.scaledSegments(36,18),rimDark);
                addRing(wheel,{0,faceSign*0.031f,0},V3{0,faceSign,0},radius*0.255f,
                        radius*0.288f,0.005f,lod.scaledSegments(30,14),castAli);
                addBoltCircle(wheel,{0,faceSign*0.033f,0},V3{0,faceSign,0},
                              radius*0.270f,5,0.0055f,0.005f,boltColor,rim,lod,0.0f);
                const int slots = lod.scaledCount(10, 3);
                for (int s = 0; s < slots; ++s) {
                    const float a = 6.283185307f * static_cast<float>(s) /
                        static_cast<float>(slots) + (faceSign > 0.0f ? 0.0f : 0.314f);
                    const V3 radial{std::cos(a), 0.0f, std::sin(a)};
                    const V3 tangent{-std::sin(a), 0.0f, std::cos(a)};
                    const V3 center = radial * (radius * 0.405f) + V3{0, faceSign * 0.0166f, 0};
                    const M4 rot = orientedBasis(radial, tangent, V3{0, -1.0f, 0.0f});
                    wheel.box(center, {radius * 0.095f, 0.0022f, 0.0016f}, slotDark, rot);
                }
                // Cross-drilled dimples across the friction face.
                const int drills = lod.scaledCount(8, 4);
                for (int d = 0; d < drills; ++d) {
                    const float a = 6.283185307f * static_cast<float>(d) /
                        static_cast<float>(drills) + (faceSign > 0.0f ? 0.157f : 0.471f);
                    const V3 radial{std::cos(a), 0.0f, std::sin(a)};
                    const V3 tangent{-std::sin(a), 0.0f, std::cos(a)};
                    const V3 center = radial * (radius * 0.430f) + V3{0, faceSign * 0.0166f, 0};
                    const M4 rot = orientedBasis(radial, tangent, V3{0, -1.0f, 0.0f});
                    wheel.box(center, {0.0042f, 0.0038f, 0.0014f}, slotDark, rot);
                }
            }
            // Center-cap / hub trim rings on both wheel faces.
            for (float faceSign : {-1.0f, 1.0f}) {
                addRing(wheel,{0,faceSign*width*0.495f,0},V3{0,faceSign,0},
                        radius*0.088f,radius*0.115f,0.006f,lod.scaledSegments(24,12),rimDark);
                addRing(wheel,{0,faceSign*width*0.502f,0},V3{0,faceSign,0},
                        radius*0.032f,radius*0.068f,0.005f,lod.scaledSegments(24,12),hubNut);
                addRing(wheel,{0,faceSign*width*0.508f,0},V3{0,faceSign,0},
                        radius*0.034f,radius*0.046f,0.004f,lod.scaledSegments(20,10),boltColor);
            }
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
            // Caliper bridge, brake pads/backing plates, bleed nipple, banjo fitting/
            // hose stub and bridge bolts. Caliper mesh stays attached to the upright
            // transform and does not spin with the wheel.
            caliper.beam({-radius*0.24f,0,radius*0.485f},{radius*0.03f,0,radius*0.485f},
                         0.052f,0.016f,0.005f,castAli);
            for(float x:{-radius*0.21f,-radius*0.02f})
                caliper.box({x,0.0f,radius*0.475f},{0.012f,0.052f,0.010f},castAli);
            for(float sign:{-1.f,1.f}) {
                caliper.box({-radius*0.105f,sign*0.022f,radius*0.43f},
                            {radius*0.115f,0.006f,radius*0.062f},padIron);
                caliper.box({-radius*0.105f,sign*0.029f,radius*0.43f},
                            {radius*0.105f,0.0015f,radius*0.050f},bronze);
                caliper.box({-radius*0.105f,sign*0.038f,radius*0.435f},
                            {radius*0.118f,0.003f,0.010f},castAli);
            }
            // Pad retaining pins and anti-rattle clip tabs across the caliper bridge.
            {
                const int pinSides=lod.scaledSegments(8,5);
                for(float px:{-radius*0.20f,-radius*0.01f})
                    caliper.cylinder({px,-0.038f,radius*0.468f},{px,0.038f,radius*0.468f},
                                     0.0042f,0.0042f,pinSides,boltColor);
                for(float sign:{-1.f,1.f})
                    caliper.box({-radius*0.105f,sign*0.041f,radius*0.468f},
                                {0.010f,0.003f,0.007f},castAli);
            }
            const float caliperTopZ = radius*0.45f + 0.031f;
            const V3 bleedBase{radius*0.035f,0.030f,caliperTopZ};
            caliper.cylinder(bleedBase,bleedBase+V3{0,0,0.012f},0.0075f,0.0065f,
                             lod.scaledSegments(10,5),bronze);
            caliper.cylinder(bleedBase+V3{0,0,0.012f},bleedBase+V3{0,0,0.021f},
                             0.0045f,0.0035f,lod.scaledSegments(8,4),boltColor);
            for(float x:{-radius*0.24f,radius*0.03f})
                addBolt(caliper,{x,0.0f,caliperTopZ},V3{0,0,1},0.0075f,0.007f,boltColor,lod,rim);
            const V3 banjoBase{-radius*0.14f,0.0f,caliperTopZ};
            caliper.cylinder(banjoBase,banjoBase+V3{0,0,0.012f},0.011f,0.0095f,
                             lod.scaledSegments(12,6),castAli);
            addBolt(caliper,banjoBase+V3{0,0,0.012f},V3{0,0,1},0.0075f,0.0065f,bronze,lod,boltColor);
            const V3 hoseStart=banjoBase+V3{0,0,0.012f};
            const V3 hoseMid={hoseStart.x-0.012f,0.0f,hoseStart.z+0.020f};
            const V3 hoseEnd=caliperHoseLocal(radius);
            caliper.smoothTube({hoseStart,hoseMid,hoseEnd},0.0045f,rubber,lod.scaledSegments(8,4));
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

        // --- Phase 7B steering kinematics (shared by moving geometry and metrics) ---
        const SteeringLayout steerLayout = makeSteeringLayout(cfg, info);
        const SteeringKinematics steerKin = steeringKinematics(cfg, steerLayout, vehicle);
        metrics.steeringWheelAngle = static_cast<double>(steerKin.wheelAngle);
        metrics.steeringRatio = static_cast<double>(kSteeringRatio);
        metrics.rackTravel = static_cast<double>(steerKin.rackTravelY);
        metrics.steeringWheelTransform = rotateAroundAxis(steerLayout.wheelHub, steerLayout.upperAxis,
                                                          steerKin.wheelAngle);
        metrics.steeringColumnTransform = rotateAroundAxis(steerLayout.cabinJoint, steerLayout.upperAxis,
                                                           steerKin.wheelAngle);
        metrics.steeringIntermediateTransform = rotateAroundAxis(steerLayout.lowerJoint,
                                                                 steerLayout.intermediateAxis,
                                                                 steerKin.wheelAngle);
        metrics.steeringPinionTransform = rotateAroundAxis(steerLayout.pinionCenter, steerLayout.pinionAxis,
                                                           steerKin.wheelAngle);
        metrics.steeringRackTransform = M4::translation({0.0f, steerKin.rackTravelY, 0.0f});
        metrics.steeringWheelAxis = steerLayout.upperAxis;
        metrics.steeringInnerTieRod[0] = steerKin.innerJoint[0];
        metrics.steeringInnerTieRod[1] = steerKin.innerJoint[1];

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
            const EngineVisualLayout L=engineVisualLayout(cfg,info);
            const float engineAngleF=static_cast<float>(engineAngle);
            // Simple accessory kinematics: crank, water-pump and alternator
            // pulleys spin with the crank at their radius ratios; the throttle
            // plate follows engine.throttle. No physics state is modified.
            {
                const Color markerSteel=palette("steel");
                const Color markerMachined=palette("aluminium");
                const auto rotatingPulley=[&](V3 center,float radius,float ratio,
                                              float faceOffset,int boltCount,
                                              float boltRadius) {
                    const float angle=engineAngleF*ratio;
                    const V3 radial{0.0f,std::cos(angle),std::sin(angle)};
                    const V3 tangent{0.0f,-std::sin(angle),std::cos(angle)};
                    const float faceX=center.x+faceOffset;
                    const V3 markerCenter{faceX-0.004f,
                        center.y+radial.y*radius*0.58f,
                        center.z+radial.z*radius*0.58f};
                    const M4 rot=orientedBasis(radial,tangent,V3{1,0,0});
                    carOpaque.box(markerCenter,
                                  {radius*0.20f,radius*0.07f,0.0035f},dark,rot);
                    addBolt(carOpaque,{faceX,center.y,center.z},V3{-1,0,0},
                            std::min(0.012f,radius*0.28f),0.008f,
                            markerSteel,lod,markerMachined);
                    const int bolts=std::max(2,lod.scaledCount(boltCount,2));
                    for(int b=0;b<bolts;++b) {
                        const float a=angle+6.283185307f*static_cast<float>(b)/
                            static_cast<float>(bolts);
                        const V3 p{faceX,center.y+std::cos(a)*radius*0.62f,
                                   center.z+std::sin(a)*radius*0.62f};
                        addBolt(carOpaque,p,V3{-1,0,0},boltRadius,boltRadius*1.1f,
                                markerMachined,lod,markerSteel);
                    }
                };
                rotatingPulley(L.crankPulley,L.crankPulleyRadius,1.0f,-0.017f,3,0.0055f);
                rotatingPulley(L.alternatorPulley,L.alternatorPulleyRadius,
                               L.crankPulleyRadius/L.alternatorPulleyRadius,
                               -0.014f,2,0.0045f);
                rotatingPulley(L.waterPumpPulley,L.waterPumpPulleyRadius,
                               L.crankPulleyRadius/L.waterPumpPulleyRadius,
                               -0.014f,3,0.0050f);
                const float plateAngle=0.16f+1.15f*
                    std::clamp(static_cast<float>(engine.throttle),0.0f,1.0f);
                for(int branch=0;branch<info.intakeBranches;++branch) {
                    const float sign=info.intakeBranches==1?1.f:
                        (branch==0?-1.f:1.f);
                    const V3 throttle{L.origin.x+L.lengthX*0.5f,
                        info.intakeBranches==1?0.f:sign*0.055f,L.plenumZ};
                    const V3 mid=throttle+V3{0.0275f,0,0};
                    carOpaque.box(mid,{0.0035f,L.throatRadius*0.82f,
                                       L.throatRadius*0.82f},bronze,
                                  M4::rotY(plateAngle));
                    carOpaque.cylinder(mid-V3{0,L.throatRadius*0.94f,0},
                                       mid+V3{0,L.throatRadius*0.94f,0},
                                       0.004f,0.004f,lod.scaledSegments(10,6),steel);
                }
            }
            // Flywheel and clutch at the rear crank flange. Transmission internals remain inside the casting.
            const V3 rearDiff=axleDifferential(1, cfg), frontDiff=axleDifferential(0, cfg);
            const V3 fly{crankX0-0.02f,0,engineOrigin.z};
            carOpaque.cylinder(fly-V3{0.022f,0,0},fly+V3{0.018f,0,0},0.108f,0.108f,
                               lod.scaledSegments(24,12),steel);
            carOpaque.cylinder(fly-V3{0.026f,0,0},fly-V3{0.021f,0,0},0.078f,0.078f,
                               lod.scaledSegments(20,10),bronze);
            addRing(carOpaque,fly+V3{0.020f,0,0},V3{1,0,0},0.094f,0.111f,0.008f,
                    lod.scaledSegments(24,12),steel);
            {
                const M4 savedModel=carOpaque.model;
                carOpaque.setModel(savedModel*M4::translation(fly)*
                                   M4::rotX(engineAngleF)*M4::translation(fly*-1.0f));
                addBoltCircle(carOpaque,fly+V3{0.018f,0,0},V3{1,0,0},0.086f,8,
                              0.006f,0.007f,steel,alloy,lod);
                addBoltCircle(carOpaque,fly-V3{0.026f,0,0},V3{-1,0,0},0.062f,6,
                              0.0055f,0.006f,steel,bronze,lod);
                const int ringTeeth=std::max(6,lod.scaledCount(20,6));
                for(int t=0;t<ringTeeth;++t) {
                    const float a=6.283185307f*static_cast<float>(t)/
                        static_cast<float>(ringTeeth);
                    const V3 radial{0.0f,std::cos(a),std::sin(a)};
                    const V3 tangent{0.0f,-std::sin(a),std::cos(a)};
                    const V3 tooth=fly+radial*0.112f;
                    carOpaque.box(tooth,{0.008f,0.006f,0.007f},
                                  palette("cast_iron"),orientedBasis(radial,tangent,V3{1,0,0}));
                }
                carOpaque.setModel(savedModel);
            }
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
                const Color cvMetal=palette("cast_aluminium");
                const Color cvNut=palette("steel");
                const int shaftSides=lod.scaledSegments(12,6);
                carOpaque.cylinder(inner,hub,0.022f,0.022f,shaftSides,shaftMetal);
                const int bootRibs=lod.scaledCount(5,2);
                const int bootSides=lod.scaledSegments(10,6);
                const int jointSides=lod.scaledSegments(12,7);
                for(int end=0;end<2;++end) {
                    const V3 joint=end?hub:inner;
                    const V3 towards=end?-axis:axis;
                    carOpaque.sphere(joint,0.036f,cvBoot,12,6);
                    // Metal CV joint housing collar around the boot throat.
                    addRing(carOpaque,joint+towards*0.004f,towards,0.028f,0.036f,0.012f,
                            jointSides,cvMetal);
                    for(int rib=0;rib<bootRibs;++rib) {
                        const float d=0.018f+0.011f*static_cast<float>(rib);
                        const float rr=0.031f-d*0.22f;
                        carOpaque.cylinder(joint+towards*d,joint+towards*(d+0.005f),
                                           rr,rr,bootSides,cvBoot,false);
                    }
                    // Large crimp clamp at the joint end and steel band clamp
                    // at the shaft end of the ribbed boot.
                    addPipeClamp(carOpaque,joint+towards*0.010f,towards,0.030f,0.010f,
                                 steel,steel,lod,true,lod.scaledSegments(12,8));
                    const float smallEnd=0.018f+0.011f*static_cast<float>(bootRibs-1)+0.011f;
                    addWeldCollar(carOpaque,joint+towards*smallEnd,towards,0.0225f,0.009f,
                                  steel,lod,12);
                }
                // Splined outer stub collar and hub retaining nut.
                const float shaftLen=length(hub-inner);
                addThreadedCollar(carOpaque,hub-axis*(shaftLen*0.30f),axis,0.0240f,0.055f,
                                  0.0022f,3,shaftMetal,lod,8);
                addBolt(carOpaque,hub+axis*0.028f,axis,0.016f,0.012f,cvNut,lod,bronze);
                const V3 radial=unit(cross(axis,V3{0,0,1}));
                const V3 crossRadial=cross(axis,radial);
                const float theta=static_cast<float>(visualWheelAngle[index]);
                const V3 axleMark=(radial*std::cos(theta)+crossRadial*std::sin(theta))*0.023f;
                carOpaque.cylinder(inner+axis*0.10f+axleMark,hub-axis*0.10f+axleMark,0.0025f,0.0025f,5,bronze,false);
            }
            // Visual exhaust tailpipe valve flaps rotate with throttle state on
            // each active bank's outlet tips. No physics/flow state is modified.
            {
                const float rearX=-static_cast<float>(cfg.cgToRear);
                const float tipMouthX=rearX-0.88f-0.15f;
                const float tipRadius=static_cast<float>(info.tailDiameter*0.5/std::sqrt(2.0))+0.0015f;
                const float flapRadius=std::max(0.004f,tipRadius-0.0055f);
                const float openAngle=0.16f+1.10f*
                    std::clamp(static_cast<float>(engine.throttle),0.0f,1.0f);
                const Color valveMetal=palette("steel");
                std::array<bool,2> bankActive{false,false};
                for(int i=0;i<info.count&&i<16;++i)
                    bankActive[static_cast<std::size_t>(std::clamp(info.cylinderBank[i],0,1))]=true;
                const int valveSides=lod.scaledSegments(10,5);
                const int shaftSides=lod.scaledSegments(8,4);
                for(int bank=0;bank<2;++bank) {
                    if(!bankActive[static_cast<std::size_t>(bank)]) continue;
                    const float sign=bank==0?-1.f:1.f;
                    for(float dy:{-tipRadius,tipRadius}) {
                        const V3 center{tipMouthX+0.030f,sign*0.27f+dy,-0.19f};
                        carOpaque.cylinder({center.x,center.y,center.z-tipRadius*0.92f},
                                           {center.x,center.y,center.z+tipRadius*0.92f},
                                           0.0018f,0.0018f,shaftSides,valveMetal);
                        const M4 savedModel=carOpaque.model;
                        carOpaque.setModel(savedModel*M4::translation(center)*M4::rotZ(openAngle));
                        carOpaque.cylinder({-0.0012f,0.0f,0.0f},{0.0012f,0.0f,0.0f},
                                           flapRadius,flapRadius,valveSides,valveMetal,true);
                        carOpaque.setModel(savedModel);
                    }
                }
            }
        }
        // --- Phase 7B animated steering mechanism: steering wheel/paddles,
        // column/intermediate shafts and U-joints, pinion gear, sliding rack bar,
        // accordion boots and inner rack-end rods. Chassis-fixed rack housing,
        // pinion tower, grommet/bracket, bearing support, column tube and shroud
        // live in the static mesh.
        {
            const Color armColor = palette("steel");
            const Color castColor = palette("cast_aluminium");
            const Color jointColor = palette("bronze");
            const Color boltColor = palette("steel");
            const Color machined = palette("aluminium");
            const Color rubberColor = palette("rubber");
            const Color carbonColor = palette("carbon_fibre");
            const Color chromeColor = palette("chrome");
            const V3 hub = steerLayout.wheelHub;
            const V3 upAxis = steerLayout.upperAxis;
            const V3 interAxis = steerLayout.intermediateAxis;
            const V3 pinionAxis = steerLayout.pinionAxis;
            const V3 wRight = steerLayout.wheelRight;
            const V3 wUp = steerLayout.wheelUp;
            const auto perpendicularBasis = [](V3 axisIn, V3& u, V3& v) {
                const V3 a = unit(axisIn);
                const V3 ref = std::abs(a.z) > 0.92f ? V3{1, 0, 0} : V3{0, 0, 1};
                u = unit(cross(a, ref));
                v = cross(a, u);
            };
            const auto addSteeringBoltCircle = [&](V3 center, V3 axis, float ringRadius,
                                                    int count, float headRadius, float headHeight,
                                                    Color color, float phase = 0.0f) {
                if (!lod.smallFasteners || count <= 0 || ringRadius <= 0.0f) return;
                const V3 w = unit(axis);
                const V3 ref = std::abs(w.z) > 0.92f ? V3{1, 0, 0} : V3{0, 0, 1};
                const V3 u = unit(cross(w, ref));
                const V3 v = cross(w, u);
                const int actual = lod.scaledCount(count, std::min(count, 3));
                for (int i = 0; i < actual; ++i) {
                    const float a = phase + 6.283185307f * static_cast<float>(i) /
                        static_cast<float>(actual);
                    const V3 radial = u * std::cos(a) + v * std::sin(a);
                    addBolt(carOpaque, center + radial * ringRadius, w, headRadius,
                            headHeight, color, lod, {}, false);
                }
            };
            const auto drawUniversalJoint = [&](V3 center, V3 axis, V3 u, V3 v) {
                const int sides = lod.scaledSegments(6, 5);
                carOpaque.cylinder(center - u * 0.020f, center + u * 0.020f,
                                   0.0065f, 0.0065f, sides, jointColor);
                carOpaque.cylinder(center - v * 0.020f, center + v * 0.020f,
                                   0.0065f, 0.0065f, sides, jointColor);
                for (float s : {-1.0f, 1.0f}) {
                    carOpaque.cylinder(center + u * (s * 0.020f),
                                       center + u * (s * 0.028f),
                                       0.0088f, 0.0075f, sides, boltColor);
                    carOpaque.cylinder(center + v * (s * 0.020f),
                                       center + v * (s * 0.028f),
                                       0.0088f, 0.0075f, sides, boltColor);
                }
                const M4 basis = orientedBasis(u, v, axis);
                for (float s : {-1.0f, 1.0f}) {
                    carOpaque.box(center + axis * 0.021f + v * (s * 0.015f),
                                  {0.013f, 0.0045f, 0.015f}, castColor, basis);
                    carOpaque.box(center - axis * 0.021f + u * (s * 0.015f),
                                  {0.0045f, 0.013f, 0.015f}, castColor, basis);
                }
                carOpaque.box(center + axis * 0.037f, {0.015f, 0.016f, 0.006f},
                              armColor, basis);
                carOpaque.box(center - axis * 0.037f, {0.016f, 0.015f, 0.006f},
                              armColor, basis);
            };

            // Rotating upper column shaft, quick-release flange and cabin U-joint.
            {
                const V3 cabin = steerLayout.cabinJoint;
                const V3 shaftSpan = hub - cabin;
                const float shaftLength = length(shaftSpan);
                const int shaftSides = lod.scaledSegments(12, 6);
                const M4 saved = carOpaque.model;
                carOpaque.setModel(saved * metrics.steeringColumnTransform);
                carOpaque.cylinder(cabin, hub, 0.0115f, 0.0115f, shaftSides, armColor);
                const int splineCount = lod.scaledCount(3, 2);
                for (int k = 0; k < splineCount; ++k) {
                    const float t = 0.46f + 0.40f * static_cast<float>(k) /
                        static_cast<float>(std::max(1, splineCount - 1));
                    addRing(carOpaque, cabin + shaftSpan * t, upAxis, 0.011f, 0.0165f,
                            0.011f, lod.scaledSegments(8, 6), machined);
                }
                const V3 marker = cabin + shaftSpan * 0.72f;
                carOpaque.cylinder(marker + wUp * 0.0125f - upAxis * 0.024f,
                                   marker + wUp * 0.0125f + upAxis * 0.024f,
                                   0.0035f, 0.0035f, lod.scaledSegments(6, 4), jointColor);
                const V3 flange = hub - upAxis * 0.058f;
                addRing(carOpaque, flange, upAxis, 0.012f, 0.030f, 0.016f,
                        lod.scaledSegments(10, 8), castColor);
                addSteeringBoltCircle(flange - upAxis * 0.008f, -upAxis, 0.022f, 4,
                                      0.0045f, 0.0045f, boltColor);
                if (shaftLength > 0.05f)
                    drawUniversalJoint(cabin, upAxis, wRight, wUp);
                carOpaque.setModel(saved);
            }

            // Rotating intermediate shaft with splines/flanges and rack U-joint.
            {
                V3 u, v;
                perpendicularBasis(interAxis, u, v);
                const V3 lower = steerLayout.lowerJoint;
                const V3 cabin = steerLayout.cabinJoint;
                const V3 shaftSpan = cabin - lower;
                const M4 saved = carOpaque.model;
                carOpaque.setModel(saved * metrics.steeringIntermediateTransform);
                carOpaque.cylinder(lower, cabin, 0.0115f, 0.0115f,
                                   lod.scaledSegments(12, 6), armColor);
                const int splineCount = lod.scaledCount(4, 2);
                for (int k = 0; k < splineCount; ++k) {
                    const float t = 0.20f + 0.60f * static_cast<float>(k) /
                        static_cast<float>(std::max(1, splineCount - 1));
                    addRing(carOpaque, lower + shaftSpan * t, interAxis, 0.011f, 0.0165f,
                            0.012f, lod.scaledSegments(8, 6), machined);
                }
                const V3 marker = lower + shaftSpan * 0.54f;
                carOpaque.cylinder(marker + u * 0.0125f - interAxis * 0.030f,
                                   marker + u * 0.0125f + interAxis * 0.030f,
                                   0.0035f, 0.0035f, lod.scaledSegments(6, 4), jointColor);
                addRing(carOpaque, lower + interAxis * 0.022f, interAxis, 0.011f, 0.026f,
                        0.014f, lod.scaledSegments(10, 8), castColor);
                addRing(carOpaque, cabin - interAxis * 0.022f, interAxis, 0.011f, 0.025f,
                        0.014f, lod.scaledSegments(10, 8), castColor);
                addSteeringBoltCircle(lower + interAxis * 0.012f, interAxis, 0.018f, 3,
                                      0.0042f, 0.0042f, boltColor);
                drawUniversalJoint(lower, interAxis, u, v);
                carOpaque.setModel(saved);
            }

            // Rotating pinion gear and shaft inside the open pinion tower.
            {
                V3 u, v;
                perpendicularBasis(pinionAxis, u, v);
                const V3 pinion = steerLayout.pinionCenter;
                const V3 lower = steerLayout.lowerJoint;
                const M4 saved = carOpaque.model;
                carOpaque.setModel(saved * metrics.steeringPinionTransform);
                carOpaque.cylinder(pinion, lower, 0.0105f, 0.0105f,
                                   lod.scaledSegments(12, 6), armColor);
                const int gearSides = lod.scaledSegments(12, 8);
                const float gearHalf = 0.006f;
                carOpaque.cylinder(pinion - pinionAxis * gearHalf,
                                   pinion + pinionAxis * gearHalf,
                                   0.022f, 0.022f, gearSides, armColor);
                const int teeth = lod.scaledCount(8, 5);
                for (int t = 0; t < teeth; ++t) {
                    const float a = 6.283185307f * static_cast<float>(t) /
                                    static_cast<float>(teeth);
                    const V3 radial = u * std::cos(a) + v * std::sin(a);
                    const V3 tangent = -u * std::sin(a) + v * std::cos(a);
                    carOpaque.box(pinion + radial * 0.0245f,
                                  {0.0032f, 0.0026f, 0.0050f}, jointColor,
                                  orientedBasis(radial, tangent, pinionAxis));
                }
                const V3 pinionMarker = pinion + pinionAxis * (gearHalf + 0.006f) +
                                        u * 0.010f;
                addBolt(carOpaque, pinionMarker, pinionAxis, 0.0050f, 0.0040f,
                        boltColor, lod, {}, false);
                addRing(carOpaque, lower - pinionAxis * 0.008f, pinionAxis, 0.010f, 0.018f,
                        0.008f, lod.scaledSegments(8, 6), machined);
                carOpaque.setModel(saved);
            }

            // Sliding rack bar and threaded end rods translating along +Y.
            {
                const float rackX = steerLayout.rackX, rackZ = steerLayout.rackZ;
                const M4 saved = carOpaque.model;
                carOpaque.setModel(saved * metrics.steeringRackTransform);
                carOpaque.cylinder({rackX, -steerLayout.rackInnerY, rackZ},
                                   {rackX, steerLayout.rackInnerY, rackZ},
                                   0.0125f, 0.0125f, lod.scaledSegments(12, 6), armColor);
                for (float sign : {-1.0f, 1.0f}) {
                    addThreadedCollar(carOpaque, {rackX, sign * 0.303f, rackZ},
                                      V3{0, sign, 0}, 0.0138f, 0.050f, 0.0016f, 1,
                                      machined, lod, 6);
                    addRing(carOpaque, {rackX, sign * 0.342f, rackZ}, V3{0, sign, 0},
                            0.013f, 0.0185f, 0.010f, lod.scaledSegments(8, 6), jointColor);
                }
                carOpaque.setModel(saved);
            }

            // Deforming accordion boots and clamps from fixed housing ends to the
            // moving rack-end rods (length changes with rack translation).
            for (int endIndex = 0; endIndex < 2; ++endIndex) {
                const float sign = endIndex == 0 ? 1.0f : -1.0f;
                const V3 bootStart{steerLayout.rackX, sign * 0.255f, steerLayout.rackZ};
                const V3 inner = steerKin.innerJoint[static_cast<std::size_t>(endIndex)];
                const V3 bootEnd{steerLayout.rackX, inner.y - sign * 0.022f, steerLayout.rackZ};
                const float bootLength = std::max(0.016f, std::abs(bootEnd.y - bootStart.y));
                const V3 actualEnd{bootStart.x, bootStart.y + sign * bootLength, bootStart.z};
                const int ridges = lod.scaledCount(3, 2);
                const int bootSides = lod.scaledSegments(10, 6);
                std::vector<std::pair<float, float>> profile;
                profile.push_back({0.029f, 0.0f});
                for (int ri = 0; ri < ridges; ++ri) {
                    const float h0 = bootLength * static_cast<float>(ri) /
                                     static_cast<float>(ridges);
                    const float h1 = bootLength * static_cast<float>(ri + 1) /
                                     static_cast<float>(ridges);
                    profile.push_back({0.031f, h0 + (h1 - h0) * 0.15f});
                    profile.push_back({0.021f, 0.5f * (h0 + h1)});
                    profile.push_back({0.031f, h0 + (h1 - h0) * 0.85f});
                }
                profile.push_back({0.017f, bootLength});
                addRevolvedProfile(carOpaque, bootStart, V3{0, sign, 0}, profile,
                                   bootSides, rubberColor);
                addPipeClamp(carOpaque, bootStart + V3{0, sign * 0.008f, 0},
                             V3{0, sign, 0}, 0.029f, 0.011f, boltColor, boltColor,
                             lod, true, 8);
                addPipeClamp(carOpaque, actualEnd - V3{0, sign * 0.007f, 0},
                             V3{0, sign, 0}, 0.018f, 0.009f, boltColor, boltColor,
                             lod, false, 8);
                addRing(carOpaque, actualEnd, V3{0, sign, 0}, 0.013f, 0.0195f, 0.008f,
                        lod.scaledSegments(8, 6), machined);
            }

            // Steering wheel assembly rotating rigidly about the column axis:
            // torus rim with rubber grips/top marker, three neutral 3/9/6 o'clock
            // spokes, hub/center cap/bolt circle, quick-release boss and shift
            // paddles behind the rim.
            {
                const M4 saved = carOpaque.model;
                carOpaque.setModel(saved * metrics.steeringWheelTransform *
                                   M4::translation(hub) *
                                   orientedBasis(wRight, wUp, upAxis));
                addTorus(carOpaque, {0, 0, 0}, V3{0, 0, 1}, kSteeringWheelRadius,
                         kWheelRimTubeRadius, lod.scaledSegments(24, 12),
                         lod.scaledSegments(6, 3), carbonColor);
                const int gripSegments = lod.scaledCount(4, 2);
                for (float centerAngle : {0.0f, 3.14159265f}) {
                    std::vector<V3> arc;
                    for (int i = 0; i <= gripSegments; ++i) {
                        const float a = centerAngle - 0.42f + 0.84f *
                            static_cast<float>(i) / static_cast<float>(gripSegments);
                        arc.push_back({std::cos(a) * kSteeringWheelRadius,
                                       std::sin(a) * kSteeringWheelRadius, 0.0f});
                    }
                    carOpaque.sweepTube(arc, 0.0185f, rubberColor,
                                        lod.scaledSegments(6, 4));
                }
                // 12 o'clock bronze centre marker (neutral top).
                carOpaque.box({0.0f, kSteeringWheelRadius, 0.0f},
                              {0.018f, 0.0165f, 0.0185f}, jointColor);
                for (float spokeAngle : {0.0f, 3.14159265f, 4.71238898f}) {
                    const M4 savedSpoke = carOpaque.model;
                    carOpaque.setModel(savedSpoke * M4::rotZ(spokeAngle));
                    carOpaque.beam({0.044f, 0.0f, 0.0f}, {0.160f, 0.0f, 0.0f},
                                   0.032f, 0.013f, 0.004f, machined);
                    carOpaque.box({0.078f, 0.0f, 0.004f}, {0.020f, 0.0055f, 0.003f},
                                  castColor);
                    addBolt(carOpaque, {0.064f, 0.0f, 0.0065f}, V3{0, 0, 1},
                            0.0060f, 0.0045f, boltColor, lod, {}, false);
                    carOpaque.setModel(savedSpoke);
                }
                // Column quick-release boss behind the wheel.
                carOpaque.cylinder({0, 0, -0.072f}, {0, 0, -0.032f},
                                   0.024f, 0.031f, lod.scaledSegments(10, 8), castColor);
                addRing(carOpaque, {0, 0, -0.058f}, V3{0, 0, 1}, 0.024f, 0.031f, 0.010f,
                        lod.scaledSegments(10, 8), armColor);
                // Hub, trimmed centre cap and bolt circle.
                carOpaque.cylinder({0, 0, -0.032f}, {0, 0, 0.016f},
                                   0.044f, 0.036f, lod.scaledSegments(14, 10), castColor);
                addRing(carOpaque, {0, 0, 0.009f}, V3{0, 0, 1}, 0.026f, 0.042f, 0.012f,
                        lod.scaledSegments(12, 9), machined);
                carOpaque.cylinder({0, 0, 0.012f}, {0, 0, 0.025f},
                                   0.024f, 0.018f, lod.scaledSegments(10, 8), chromeColor);
                addRing(carOpaque, {0, 0, 0.025f}, V3{0, 0, 1}, 0.009f, 0.019f, 0.004f,
                        lod.scaledSegments(10, 8), carbonColor);
                addBolt(carOpaque, {0, 0, 0.027f}, V3{0, 0, 1}, 0.008f, 0.006f,
                        boltColor, lod, {}, false);
                addSteeringBoltCircle({0, 0, 0.0175f}, V3{0, 0, 1}, 0.030f, 4,
                                      0.0050f, 0.0050f, boltColor);
                // Left/right shift paddles behind the rim (rotate with wheel).
                for (float side : {-1.0f, 1.0f}) {
                    carOpaque.box({side * 0.066f, -0.006f, -0.028f},
                                  {0.020f, 0.006f, 0.003f}, castColor);
                    const M4 savedPad = carOpaque.model;
                    carOpaque.setModel(savedPad *
                                       M4::translation({side * 0.112f, -0.006f, -0.032f}) *
                                       M4::rotZ(side * 0.18f));
                    carOpaque.box({0, 0, 0}, {0.032f, 0.011f, 0.0045f}, machined);
                    if (lod.smallFasteners)
                        carOpaque.box({side * 0.026f, 0.0f, 0.0f}, {0.006f, 0.009f, 0.0052f},
                                      jointColor);
                    addBolt(carOpaque, {-side * 0.020f, 0.0f, 0.006f}, V3{0, 0, 1},
                            0.0055f, 0.0040f, boltColor, lod, {}, false);
                    carOpaque.setModel(savedPad);
                }
                carOpaque.setModel(saved);
            }
        }

        // --- Moving suspension arms, springs, dampers, steering links, hubs, brakes and ARBs ---
        {
            const Color armColor = palette("steel");
            const Color springColor = material(0.92f, 0.52f, 0.03f, 0.24f, 0.35f, 1.0f, 0.75f);
            const Color damperColor = palette("aluminium");
            const Color jointColor = palette("bronze");
            const Color boltColor = palette("steel");
            const Color castColor = palette("cast_aluminium");
            const Color rubber = palette("rubber");
            const Color machined = palette("aluminium");
            const float radius = static_cast<float>(cfg.tire.radius);
            const float staticWheelZ = static_cast<float>(cfg.tire.radius - cfg.cgHeight);
            const auto uprightPointFor = [&](std::size_t index, V3 p) {
                const V3 world = transformPoint(metrics.uprightTransforms[index], p);
                return toV3(inverse.rotate(Vec3{world.x, world.y, world.z} - carPos));
            };
            for (int i = 0; i < 4; ++i) {
                const auto index = static_cast<std::size_t>(i);
                const double side = (i == frontLeft || i == rearLeft) ? 1.0 : -1.0;
                const float sign=static_cast<float>(side);
                const float axle=static_cast<float>(i<2?cfg.cgToFront:-cfg.cgToRear);
                const auto uprightPoint=[&](V3 p) { return uprightPointFor(index, p); };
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
                // Forged A-arm webs near the outer ball joints.
                addGusset(carOpaque,lowerOuter,lowerFront-lowerOuter,lowerRear-lowerOuter,0.010f,armColor);
                addGusset(carOpaque,upperOuter,upperFront-upperOuter,upperRear-upperOuter,0.008f,armColor);
                // Inner pivot cups/bushings, sleeve rings and clevis bolts.
                for(V3 joint:{lowerFront,lowerRear,upperFront,upperRear}) {
                    const int pivotSides=lod.scaledSegments(14,6);
                    carOpaque.cylinder(joint-V3{0.025f,0,0},joint+V3{0.025f,0,0},
                                       0.022f,0.022f,pivotSides,jointColor);
                    addRing(carOpaque,joint,V3{1,0,0},0.021f,0.031f,0.034f,pivotSides,castColor);
                    addBolt(carOpaque,joint+V3{0.025f,0,0},V3{1,0,0},0.013f,0.009f,
                            boltColor,lod,jointColor);
                    addBolt(carOpaque,joint-V3{0.025f,0,0},V3{-1,0,0},0.013f,0.009f,
                            boltColor,lod,jointColor);
                }
                carOpaque.beam(lowerOuter,upperOuter,0.044f,0.046f,0.010f,damperColor);
                carOpaque.sphere(lowerOuter,0.026f,jointColor,10,5);
                carOpaque.sphere(upperOuter,0.026f,jointColor,10,5);
                // Outer ball-joint cups, rubber dust boots and castle nuts.
                for(float zsign:{-1.f,1.f}) {
                    const V3 center=zsign<0.0f?lowerOuter:upperOuter;
                    const V3 toward=zsign<0.0f?V3{0,0,1}:V3{0,0,-1};
                    addRing(carOpaque,center,V3{0,0,1},0.019f,0.034f,0.014f,
                            lod.scaledSegments(16,7),boltColor);
                    carOpaque.cylinder(center+toward*0.010f,center+toward*0.034f,
                                       0.027f,0.018f,lod.scaledSegments(12,6),rubber);
                    addBolt(carOpaque,center+toward*0.036f,toward,0.010f,0.008f,
                            boltColor,lod,jointColor);
                }
                // Upright knuckle hub carrier, bearing housing/cap, hub flange and ABS sensor/cable.
                const V3 uprightMid=uprightPoint({0,-sign*inboard,0});
                const V3 bearingInboard=uprightPoint({0,-sign*(inboard+0.030f),0});
                const V3 bearingOutboard=uprightPoint({0,-sign*(inboard-0.065f),0});
                const V3 bearingCenter=(bearingInboard+bearingOutboard)*0.5f;
                const V3 bearingAxis=unit(bearingOutboard-bearingInboard);
                const int bearingSides=lod.scaledSegments(20,10);
                carOpaque.cylinder(bearingInboard,bearingOutboard,0.052f,0.046f,
                                   bearingSides,castColor);
                addRing(carOpaque,bearingInboard,-bearingAxis,0.018f,0.054f,0.012f,
                        bearingSides,boltColor);
                addBoltCircle(carOpaque,bearingInboard-bearingAxis*0.012f,-bearingAxis,
                              0.036f,5,0.0065f,0.006f,boltColor,machined,lod);
                addRing(carOpaque,bearingOutboard,bearingAxis,0.024f,0.060f,0.012f,
                        bearingSides,boltColor);
                carOpaque.beam(uprightMid,bearingCenter,0.060f,0.080f,0.012f,castColor);
                addCastRibs(carOpaque,uprightMid+V3{0,sign*0.022f,0},V3{0,sign,0},
                            V3{0,0,1},0.085f,0.036f,3,0.008f,0.006f,castColor,lod);
                const V3 absA=uprightPoint({0.025f,-sign*(inboard+0.010f),0.052f});
                const V3 absB=uprightPoint({0.070f,-sign*(inboard+0.010f),0.052f});
                carOpaque.cylinder(absA,absB,0.012f,0.010f,
                                   lod.scaledSegments(12,6),castColor);
                addBolt(carOpaque,absB,unit(absB-absA),0.007f,0.006f,boltColor,lod,machined);
                const V3 absBody{axle+(i<2?0.05f:-0.05f),sign*(pivotY(cfg)+0.045f),
                                 staticWheelZ+0.020f};
                const V3 absMid=absA+(absBody-absA)*0.5f+V3{0.015f,sign*0.015f,0.035f};
                carOpaque.smoothTube({absA,absMid,absBody},0.0045f,rubber,
                                     lod.scaledSegments(8,4));
                const V3 lowerMount=lowerOuter*0.76f+(lowerFront+lowerRear)*0.12f;
                const V3 topMount{axle,innerY,0.115f};
                const V3 damper=topMount-lowerMount;
                const V3 bottomSeat=lowerMount+damper*0.14f, topSeat=topMount-damper*0.10f;
                const V3 damperDir=unit(damper);
                const V3 eyeAxis{1.0f,0.0f,0.0f};
                // Damper body, threaded sleeve, adjuster collar, spring seats/retainers,
                // bump stop, rod, top-mount isolator and spring helix.
                carOpaque.cylinder(lowerMount,lowerMount+damper*0.58f,0.027f,0.027f,
                                   lod.scaledSegments(14,7),damperColor);
                carOpaque.cylinder(lowerMount+damper*0.50f,topMount,0.012f,0.012f,
                                   lod.scaledSegments(12,6),jointColor);
                carOpaque.cylinder(lowerMount-eyeAxis*0.032f,lowerMount+eyeAxis*0.032f,
                                   0.018f,0.018f,lod.scaledSegments(14,7),jointColor);
                addBolt(carOpaque,lowerMount+eyeAxis*0.032f,eyeAxis,0.011f,0.0085f,
                        boltColor,lod,jointColor);
                addBolt(carOpaque,lowerMount-eyeAxis*0.032f,-eyeAxis,0.011f,0.0085f,
                        boltColor,lod,jointColor);
                addThreadedCollar(carOpaque,lowerMount+damper*0.135f,damperDir,
                                  0.0275f,0.085f,0.0028f,6,damperColor,lod,14);
                addRing(carOpaque,lowerMount+damper*0.205f,damperDir,0.026f,0.038f,0.016f,
                        lod.scaledSegments(18,8),jointColor);
                carOpaque.cylinder(bottomSeat,bottomSeat+damper*0.035f,0.052f,0.052f,
                                   lod.scaledSegments(18,9),damperColor);
                carOpaque.cylinder(topSeat-damper*0.035f,topSeat,0.052f,0.052f,
                                   lod.scaledSegments(18,9),damperColor);
                addRing(carOpaque,bottomSeat+damper*0.010f,damperDir,0.024f,0.060f,0.006f,
                        lod.scaledSegments(18,10),damperColor);
                addRing(carOpaque,topSeat-damper*0.010f,damperDir,0.024f,0.060f,0.006f,
                        lod.scaledSegments(18,10),damperColor);
                addRing(carOpaque,bottomSeat+damper*0.040f,damperDir,0.016f,0.058f,0.007f,
                        lod.scaledSegments(18,10),damperColor);
                addRing(carOpaque,topSeat-damper*0.040f,damperDir,0.010f,0.058f,0.007f,
                        lod.scaledSegments(18,10),damperColor);
                addWeldCollar(carOpaque,lowerMount+damper*0.30f,damperDir,0.027f,0.016f,
                              boltColor,lod,16);
                const V3 bumpBase=lowerMount+damper*0.72f;
                carOpaque.cylinder(bumpBase,bumpBase+damper*0.08f,0.021f,0.015f,
                                   lod.scaledSegments(12,6),rubber);
                addRing(carOpaque,bumpBase,damperDir,0.011f,0.023f,0.006f,
                        lod.scaledSegments(12,6),castColor);
                addRing(carOpaque,topMount,damperDir,0.016f,0.046f,0.012f,
                        lod.scaledSegments(20,10),damperColor);
                addRing(carOpaque,topMount+damperDir*0.007f,damperDir,0.012f,0.032f,0.012f,
                        lod.scaledSegments(20,10),rubber);
                addBoltCircle(carOpaque,topMount+damperDir*0.014f,damperDir,0.036f,4,
                              0.006f,0.006f,boltColor,machined,lod);
                carOpaque.helix(bottomSeat,topSeat,0.044f,6.0f,springColor,0.0075f,
                                lod.scaledSegments(40,18));
                // Steering/tie rod with moving inner rack-end joint for the front
                // axle (fixed chassis pickup for rear toe links), inner boot,
                // threaded adjuster, outer ball-joint boot and nut.
                const V3 rack = i<2 ? steerKin.innerJoint[index]
                                    : V3{axle-0.11f,sign*0.34f,-0.16f};
                const V3 tie=uprightPoint({i<2?0.075f:-0.075f,-sign*inboard,-0.025f});
                if (i<2) metrics.steeringOuterTieRod[index]=tie;
                const V3 tieVec=tie-rack;
                const V3 tieDir=unit(tieVec);
                const float tieLength=length(tieVec);
                carOpaque.cylinder(rack,tie,0.012f,0.012f,lod.scaledSegments(12,6),armColor);
                carOpaque.sphere(tie,0.019f,jointColor,lod.scaledSegments(10,5),5);
                carOpaque.sphere(rack,0.021f,jointColor,lod.scaledSegments(10,5),5);
                carOpaque.cylinder(rack+tieDir*0.020f,rack+tieDir*0.050f,0.021f,0.014f,
                                   lod.scaledSegments(12,6),rubber);
                addPipeClamp(carOpaque,rack+tieDir*0.034f,tieDir,0.018f,0.010f,
                             boltColor,boltColor,lod,true,12);
                addThreadedCollar(carOpaque,rack+tieDir*(tieLength*0.50f),tieDir,
                                  0.0125f,0.055f,0.0018f,4,boltColor,lod,12);
                addRing(carOpaque,rack+tieDir*(tieLength*0.50f-0.035f),tieDir,
                        0.011f,0.016f,0.012f,lod.scaledSegments(14,6),jointColor);
                addRing(carOpaque,rack+tieDir*(tieLength*0.50f+0.035f),tieDir,
                        0.011f,0.016f,0.012f,lod.scaledSegments(14,6),jointColor);
                carOpaque.cylinder(tie-tieDir*0.004f,tie-tieDir*0.028f,0.025f,0.016f,
                                   lod.scaledSegments(12,6),rubber);
                addRing(carOpaque,tie,V3{0,0,1},0.014f,0.026f,0.012f,
                        lod.scaledSegments(14,6),boltColor);
                addBolt(carOpaque,tie+V3{0,0,0.016f},V3{0,0,1},0.009f,0.008f,
                        boltColor,lod,jointColor);
                // Flexible brake hose from the caliper banjo stub to the chassis fitting.
                const V3 hoseStart=uprightPoint(caliperHoseLocal(radius));
                const V3 hoseBody=brakeBodyAnchor(cfg,i);
                const V3 hoseMid=hoseStart+(hoseBody-hoseStart)*0.45f+V3{0,0,0.025f};
                carOpaque.smoothTube({hoseStart,hoseMid,hoseBody},0.0048f,rubber,
                                     lod.scaledSegments(8,4));
                addBolt(carOpaque,hoseBody,unit(hoseMid-hoseBody),0.0085f,0.007f,
                        boltColor,lod,machined);
            }
            // --- Anti-roll bars and drop links following the lower-arm attachments ---
            {
                const auto lowerAttach=[&](int cornerIndex) {
                    const auto idx=static_cast<std::size_t>(cornerIndex);
                    const float side=(cornerIndex==frontLeft||cornerIndex==rearLeft)?1.f:-1.f;
                    const float axle=static_cast<float>(cornerIndex<2?cfg.cgToFront:-cfg.cgToRear);
                    const float inboard=cornerIndex<2?0.100f:0.125f;
                    const V3 lowerOuter=uprightPointFor(idx,{0,-side*inboard,-0.105f});
                    const float innerY=side*pivotY(cfg);
                    const V3 lowerFront{axle+0.20f,innerY,-0.235f};
                    const V3 lowerRear{axle-0.20f,innerY,-0.235f};
                    const V3 armMid=(lowerFront+lowerRear)*0.5f;
                    V3 attach=armMid+(lowerOuter-armMid)*0.70f;
                    attach.z+=0.022f;
                    return attach;
                };
                for(int axleIndex=0;axleIndex<2;++axleIndex) {
                    const float axle=static_cast<float>(axleIndex==0?cfg.cgToFront:-cfg.cgToRear);
                    const float barX=antiRollBarX(cfg,axleIndex);
                    const int barSides=lod.scaledSegments(12,6);
                    carOpaque.cylinder({barX,-kAntiRollBarHalfWidth,kAntiRollBarZ},
                                       {barX,kAntiRollBarHalfWidth,kAntiRollBarZ},
                                       0.012f,0.012f,barSides,armColor);
                    for(int sideIndex=0;sideIndex<2;++sideIndex) {
                        const int cornerIndex=axleIndex*2+sideIndex;
                        const float side=sideIndex==0?1.f:-1.f;
                        const V3 attach=lowerAttach(cornerIndex);
                        const V3 corner{barX,side*kAntiRollBarHalfWidth,kAntiRollBarZ};
                        const V3 armEnd{axle,side*kAntiRollBarHalfWidth,attach.z+0.100f};
                        carOpaque.cylinder(corner,armEnd,0.010f,0.010f,
                                           barSides,armColor);
                        carOpaque.sphere(corner,0.015f,armColor,
                                         lod.scaledSegments(10,5),4);
                        carOpaque.cylinder(armEnd,attach,0.0075f,0.0075f,
                                           lod.scaledSegments(10,5),armColor);
                        carOpaque.sphere(armEnd,0.014f,jointColor,
                                         lod.scaledSegments(10,5),4);
                        carOpaque.sphere(attach,0.014f,jointColor,
                                         lod.scaledSegments(10,5),4);
                        const V3 dropMid=(armEnd+attach)*0.5f;
                        addRing(carOpaque,dropMid,unit(attach-armEnd),0.008f,0.014f,0.032f,
                                lod.scaledSegments(12,6),boltColor);
                        addBolt(carOpaque,attach+V3{0,0,-0.012f},V3{0,0,-1},
                                0.008f,0.007f,boltColor,lod,machined);
                    }
                }
            }
        }
        (void)carTransparent;
}

} // namespace kinetra
