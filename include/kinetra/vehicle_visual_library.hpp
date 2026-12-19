#pragma once

#include "kinetra/vehicle_visual_model.hpp"

#include <span>
#include <string_view>
#include <utility>
#include <vector>

// Renderer-independent shared visual detail library (Phase 1).
//
// - Named PBR material palette matching vehicleVisualMaterialIds().
// - Generic deterministic detail primitives built on kinetra::visual::Builder:
//   bolts/washers, bolt circles, flanges, rings, lathed profiles, pipe clamps,
//   weld collars, cast ribs, gussets, grooved pulleys and vented rotors.
// - VehicleVisualLod detail-density settings shared by the static and dynamic
//   vehicle builders. The library has no OpenGL/Windows dependency.
namespace kinetra::visual {

struct VehicleVisualMaterialDefinition {
    std::string_view id;
    Color color;
};

// The palette order is the canonical material ID order.
[[nodiscard]] std::span<const VehicleVisualMaterialDefinition> vehicleVisualMaterialPalette();
[[nodiscard]] bool isVehicleVisualMaterial(std::string_view id);
// Unknown IDs return a safe neutral fallback colour; use isVehicleVisualMaterial()
// or the Or() overload when the caller needs explicit validation/fallback.
[[nodiscard]] Color vehicleVisualMaterialColor(std::string_view id);
[[nodiscard]] Color vehicleVisualMaterialColorOr(std::string_view id, Color fallback);
[[nodiscard]] Color vehicleVisualMaterialFallback();

enum class VehicleVisualLod {
    full = 0,
    reduced = 1,
    minimal = 2,
};

struct VehicleVisualLodSettings {
    VehicleVisualLod lod{VehicleVisualLod::full};
    const char* name{"full"};
    float detailDensity{1.0f};
    int boltSides{6};
    bool washers{true};
    bool smallFasteners{true};
    bool smallClamps{true};

    // Deterministic segment reduction for small round parts and tubes.
    [[nodiscard]] int scaledSegments(int fullSegments, int minimum = 4) const;
    // Deterministic count reduction for ring fasteners, ribs and vanes.
    [[nodiscard]] int scaledCount(int fullCount, int minimum = 1) const;
};

[[nodiscard]] const VehicleVisualLodSettings& vehicleVisualLodSettings(VehicleVisualLod lod);
[[nodiscard]] const char* vehicleVisualLodName(VehicleVisualLod lod);

// --- Fasteners -------------------------------------------------------------

// Flat washer disc centred at `center` along `axis`.
void addWasher(Builder& b, V3 center, V3 axis, float outerRadius, float thickness,
               Color color, int sides = 12);

// Hex/rounded bolt head with optional washer. `seat` is the mounting surface;
// the head extends along `axis`.
void addBolt(Builder& b, V3 seat, V3 axis, float headRadius, float headHeight,
             Color headColor, const VehicleVisualLodSettings& lod,
             Color washerColor = {}, bool washer = true);

// Evenly spaced bolt ring in the plane normal to `axis`, seated at `center`.
void addBoltCircle(Builder& b, V3 center, V3 axis, float ringRadius, int count,
                   float headRadius, float headHeight, Color headColor,
                   Color washerColor, const VehicleVisualLodSettings& lod,
                   float phase = 0.0f);

// Evenly spaced fastener row between `start` and `end`, seated on a surface
// with outward `axis`. Count and small-fastener inclusion scale with LOD.
void addBoltRow(Builder& b, V3 start, V3 end, V3 axis, int count,
                float headRadius, float headHeight, Color headColor,
                Color washerColor, const VehicleVisualLodSettings& lod,
                float inset = 0.0f);

// --- Rings, lathes, flanges and pulleys ------------------------------------

// Annular ring (pipe/washer/rotor profile) centred at `center` along `axis`.
void addRing(Builder& b, V3 center, V3 axis, float innerRadius, float outerRadius,
             float thickness, int sides, Color color);

// Smooth torus (steering-wheel rim / rounded hand grip) centred at `center`
// with its hole axis along `axis`. Major/minor segment counts are explicit so
// callers can scale them with LOD.
void addTorus(Builder& b, V3 center, V3 axis, float majorRadius, float minorRadius,
              int majorSides, int minorSides, Color color);

// Revolve a (radius, axialDistance) profile strip around an arbitrary axis.
void addRevolvedProfile(Builder& b, V3 origin, V3 axis,
                        const std::vector<std::pair<float, float>>& profile,
                        int sides, Color color);

// Bolted flange ring with a fastener ring on the +axis face.
void addFlange(Builder& b, V3 center, V3 axis, float innerRadius, float outerRadius,
               float thickness, Color flangeColor, int boltCount, float boltRadius,
               Color boltColor, Color washerColor, const VehicleVisualLodSettings& lod,
               int sides = 24, bool boltsOnBothFaces = false);

// Pipe/tube clamp band with a small screw head. Omitted at minimal LOD when
// lod.smallClamps is false.
void addPipeClamp(Builder& b, V3 center, V3 axis, float tubeRadius, float width,
                  Color bandColor, Color boltColor, const VehicleVisualLodSettings& lod,
                  bool withTab = true, int sides = 16);

// Raised weld collar/band around a tube.
void addWeldCollar(Builder& b, V3 center, V3 axis, float tubeRadius, float width,
                   Color color, const VehicleVisualLodSettings& lod, int sides = 16);

// Lathed threaded/adjuster sleeve with alternating ridges around `axis`.
// Ridge count and cross-section sides scale with LOD.
void addThreadedCollar(Builder& b, V3 center, V3 axis, float baseRadius, float width,
                       float ridgeDepth, int ridgeCount, Color color,
                       const VehicleVisualLodSettings& lod, int fullSides = 16);

// Closed ring profile with alternating grooves around `axis` (crank pulley).
void addGroovedPulley(Builder& b, V3 center, V3 axis, float radius, float width,
                      int grooves, Color color, const VehicleVisualLodSettings& lod,
                      int fullSides = 24);

// Two friction plates with internal cooling vanes.
void addVentedRotor(Builder& b, V3 center, V3 axis, float innerRadius, float outerRadius,
                    float outerHalfThickness, float gapHalfThickness, int vaneCount,
                    Color discColor, const VehicleVisualLodSettings& lod,
                    int fullSides = 64);

// --- Structural cast/frame details -----------------------------------------

// Triangular gusset plate spanning legA/legB from `corner` with thickness along
// the plate normal.
void addGusset(Builder& b, V3 corner, V3 legA, V3 legB, float thickness, Color color);

// Raised parallel cast ribs on a panel whose surface plane passes through
// `center` with outward `normal`. Ribs run along `along`.
void addCastRibs(Builder& b, V3 center, V3 normal, V3 along, float alongLength,
                 float acrossSpan, int count, float ribWidth, float ribHeight,
                 Color color, const VehicleVisualLodSettings& lod);

// Right-handed orientation matrix from basis vectors (columns x,y,z).
[[nodiscard]] M4 orientedBasis(V3 x, V3 y, V3 z);

} // namespace kinetra::visual
