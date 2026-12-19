# Exposed vehicle visual model plan

## References and dimensions

The 2008 Audi R8 is the engineering reference for the default mid-engine AWD visual package. Its wheelbase is 2.650 m, length 4.431 m, width 1.904 m, front track 1.632 m and rear track approximately 1.56–1.60 m. The existing physical preset uses one 1.62 m track, a 0.34 m tire radius, 0.45 m CG height and axle stations +1.51/-1.14 m. Preserve those simulation dimensions exactly. The body-in-white uses aluminum extrusions, cast nodes and sheets, with front and rear double wishbones. Reference 19-inch tires are 235/35 front and 295/30 rear. Packaging dimensions unavailable in the sources are engineering approximations.

- [Audi 2008 service training, architecture and running gear](https://studylib.net/doc/28588270/ssp-99b703-the-2008-audi-r8-vehicle-introduction)
- [Audi 2008 dimension drawing and wheel specifications](https://autocatalogarchive.com/wp-content/uploads/2016/08/Audi-R8-2008-CA.pdf#page=4)
- [Contemporary drivetrain and suspension image](https://www.motortrend.com/reviews/2008-audi-r8)
- [Audi R8 LMS technical information](https://www.ausringers.com/downloads/Audi-R8-LMS-info.pdf#page=17)

## Defects and implementation

- Structure: the prototype uses constant straight tubes and crossbars through the engine bay; substitute a connected aluminum extrusion frame with tapered front and rear cradles, sill and bulkhead load paths, and actual suspension pickup coordinates.
- Engine: transparent full boxes overlap cylinders and obscure the exposed internals. Use opaque lower crankcase webs and sectional bank/head castings with deliberate cutaways, rims, fasteners, intake and exhaust ports referenced to actual cylinder stations. Use the existing valve lift function and real crank phase. Preserve support for inline and opposed-bank engines.
- Driveline: fake coaxial meshing gears and shafts with floating rotating markers. Connect casings, bellhousing and axle stations through visibly continuous differential and articulated CV shafts. Use wheel/differential motion available in the snapshot; keep casing cutaways deliberate.
- Suspension: anchor chassis pickups at fixed chassis positions and use the exact per-wheel steering, camber and world wheel center to pose the outboard joints. Coilover seats and damper rods attach to those same points.
- Wheels: correct tire/rim profile proportions, add relief tread and vented brake rotor geometry, use nonrotating calipers and per-wheel state. Keep radial deformation separate from the wheel hardware.
- Exhaust: continuously curved individual headers with actual bank assignment, connected collectors, resonator/muffler cases and hollow outlet tips. Distinguish the schematic visual routing from unresolved acoustic packaging.
- Rendering: use bevels and smoother profiles, consistent material roughness, fix inward box normals, tighten the car-centered shadow frustum, preserve existing real-time caching and independent physics.

## Acceptance

1. Axles and wheel radii match the vehicle preset; chassis mounts, shaft joints, valve motion and wheel poses follow the existing physics state without changes to the drivetrain interfaces.
2. All four before/after camera captures are visually inspected, checking disconnected components, unwanted transparency, clipping, normals, tread and contact. Alternate engine presets must build and visibly fit.
3. Build and CPU validation pass; aim for the existing 60 FPS pacing with comparable camera timings and no material regression in physics or audio. Record actual performance and imperfections.
4. Commit visual-only changes to codex/vehicle-visuals. Do not modify the main worktree or merge into the concurrent agent's branch.

## Implementation and measured validation

The visual implementation is confined to the drive renderer. Chassis extrusions have chamfered sections, connected sills and bulkheads, separate front/rear cradles and suspension towers. Engine and transmission mounts and exhaust hangers connect the assemblies to the frame. The three front heat exchangers follow Audi's service training (19, cooling-system diagram). Their fins and supply/return hoses are visual packaging geometry. [Audi cooling-system documentation](https://studylib.net/doc/28588270/ssp-99b703-the-2008-audi-r8-vehicle-introduction)

Cylinder stations and bank angles determine engine placement, crankcase sections, head hardware, headers and intake routing. The renderer evaluates the core valve lift function with local crank phase and cam offsets. Intake branch and plenum counts, intake/primary/tail diameters, throttle and airbox diameters, muffler dimensions, collector volume and resonator dimensions come from the engine configuration. One or two plenum bodies and H/X connections follow the configured topology. Individual crank webs and connecting rods track their corresponding journals. Gearbox and differential casings replace nonmeshing schematic teeth. Axle shafts have CV joints, bellows and rotating surface markers, and the forward shaft marker follows the front wheel angles and the configured final drive. Rear/front-drive variants selectively omit unsupported drive shafts.

Suspension inner pivots are chassis-fixed. Outboard links use a road-aligned tangent frame, individual wheel steer and camber, and physical wheel height. Front and rear visual tire widths are 235 and 295 mm, with the shared physical radius and center track preserved. Tread recesses are part of the continuous tire mesh. The contact shader flattens only tire vertices below the simulated road plane, including the shadow pass. The brake, hub and rim are rigid with a separate nonrotating caliper. Vented discs have two friction plates and internal supporting vanes. Materials, normal winding and the car-centered shadow view were refined, and inspection cameras center the model in the unobstructed viewport.

Two visual refinement passes were driven by the screenshots. The initial prototype showed floating brackets, low-detail straight tube connections, metallic-looking rubber, and intersecting transparent engine casing. An intermediate implementation revealed overlapping shoulder tread polygons and inline-six intake clearance; the final implementation uses geometric recesses and a shifted firewall chosen from engine length.

### Reproduce

From the isolated checkout, in PowerShell:

    ./scripts/build.ps1 -ToolchainRoot 'C:/Users/Eric Tibratt/Documents/ChatGPT/Fluid Sim 3D/.tools' -BuildDirectory build/visual -Test -Install
    ./scripts/drive3d_smoke.ps1 -OutputDirectory captures/visual-smoke -Threads 10 -Seconds 6

The final extended capture set contains the four standard cameras, a nonzero steering capture, an inline-six and a boxer-six. The full release set can be reproduced with these commands:

    $dir = (New-Item -ItemType Directory -Force captures/visual-delivery).FullName
    foreach ($case in @(@('chase','v8','chase',6),@('front','v8','front',6),@('orbit','v8','orbit',6),@('engine','v8','engine',6),@('turn','v8','orbit',10),@('inline6','inline6','engine',6),@('boxer6','boxer6','engine',6))) {
        $name,$preset,$camera,$seconds = $case
        $exe = (Resolve-Path 'out/kinetra_drive.exe').Path
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds {4} --threads 10 --camera {1} --capture "{2}" --log "{3}"' -f $cfg,$camera,(Join-Path $dir "$name.bmp"),(Join-Path $dir "$name.txt"),$seconds
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $name" }
    }
    python scripts/validate_vehicle_views.py captures/visual-delivery

Autopilot captures fix the selected camera and 1434 × 869 client dimensions, with a separate capture-window title and class. This keeps the benchmark reproducible while the other agent runs the normal drive window.

The checker requires an image and log per case, a positive simulation run with the expected engine preset and camera, at least 55 FPS, wheel center error no greater than 10 micrometers and steering/camber angle errors no greater than 0.001 degrees. The turn case requires at least 0.1 degrees of steering. Physics throughput and software audio starvation are printed for comparison. These are capture-time visual checks, and the physics core's separate CTest suite covers underlying vehicle and engine behavior.

### Remaining limitations

This is an original engineering visualization of a mid-engine car influenced by the R8 reference. Factory CAD, exact cast wall thicknesses, suspension pickup measurements, wheel-specific loaded tire carcass shapes, detailed transmission internals, and verified exhaust routing remain unavailable. The cooling assembly is visual. The tire's surface-plane contact flattening is a simple deformation of tread geometry. The spring and damper endpoints follow the reduced-order per-wheel suspension state; the core does not solve a complete linkage kinematic or force-deflection model. Visual header and collector package geometry remains an approximation of the acoustic network, whose numerical pipe geometry is unchanged. Ambient lighting and sampled shadows are real-time approximations; a calibrated visual material/lighting workflow and dedicated proximity AO would require further work.

### Integration

This branch is based on bffc10d. It changes only the drive renderer, this modelling report and a visual capture checker. OpenCode has advanced master independently with selectable gearbox types (observed c3aa892), including changes to the same drive-desktop translation unit. When explicitly authorized, integrate the visual checkpoint into a clean destination branch, preserving OpenCode's session constructor, gearbox selection/input, HUD and logging code. Rebuild and rerun the seven-camera validation after integration. The physics/session/driveline interfaces were left untouched by the visual branch.

### Release measurements

All seven release captures in captures/visual-delivery passed the checker at 1434 × 869 pixels. The six-second V8 camera tests used the same 10 physics workers and autopilot as the reference at bffc10d.

| View | Reference FPS | Release FPS | Reference P99 frame ms | Release P99 frame ms | Release physics × wall time | Release audio underruns |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Chase | 59.99 | 59.99 | 27.56 | 17.69 | 1.000 | 0 |
| Front | unavailable | 60.02 | unavailable | 22.27 | 1.000 | 0 |
| Orbit | 59.98 | 59.99 | 17.81 | 19.18 | 0.994 | 0 |
| Engine | 59.96 | 59.91 | 19.16 | 19.68 | 1.000 | 0 |

The initial front reference unexpectedly reported a 1 × 1 client area, so it has no comparable screenshot or performance result. The initial reference series also experienced physical throughput of 0.65–0.72× on the three valid views and 471–587 starved blocks. The host was shared with the concurrent agent. The later fixed-size repeat establishes the renderer's measured 60 FPS operation under the final conditions. It cannot isolate a speedup attributable to the geometry. Intermediate malformed-resolution or loaded runs had slower physics and rendering, including 43 FPS under variable host conditions. Raw intermediate logs remain in captures/visual-iteration1, captures/visual-after, captures/visual-repeat, captures/visual-verified and captures/visual-release.

The ten-second turn capture reached 4.118 degrees steering, 9.9 m/s² lateral acceleration and 60.01 FPS. Across the seven valid release cases, maximum wheel-center error was 2.33 micrometers, maximum steer error 4.88e-7 degrees and maximum camber error 1.12e-7 degrees. The inline-six held 60.00 FPS at 0.990× physics with 14 starved audio blocks; the boxer-six held 60.00 FPS at 1.000× with zero starved blocks. The V8 and boxer-six runs recorded zero software audio underruns. Two CPU CTest suites passed on the completed visual branch, including the 14-DOF vehicle, engine, torque coupling and stability validations. The final window-only refinement was rebuilt and verified in all seven real rendering cases.

Before screenshots and logs are in captures/visual-before. Final engine, front, orbit, chase, turn, inline-six and boxer-six screenshots and logs are in captures/visual-delivery. The original source PNGs were reviewed visually. The final geometry preserves the physical wheelbase of 2.650 m and the same per-wheel simulation state, fixed vehicle preset and mechanical/thermal solver. Genuine gearbox internals and finer cast forms require further geometry measurements. Frame timing under heavier concurrent workloads remains variable.

## Phase 1 geometry refinement (2026-12-19)

This checkpoint revises the exposed vehicle packaging after close-up review of the
inconsistent cabin frame and tightly intersecting boxer headers. The work is based
on f0bb096 in the independent branch codex/vehicle-geometry-phase1. It is a visual
model in chassis-local SI units. The simulated pipe lengths and gas network remain
the calibrated physics representation.

### Geometry

- The cabin now has a single sill on each side, matching front/rear roof nodes,
  a continuous roof perimeter, connected floor cross-members and short corner
  braces. Front and rear cradle longitudinals connect exactly at the lower
  suspension nodes and bumper crossbars. The static model uses the existing
  suspension's 0.20 m and 0.16 m inboard longitudinal pickup offsets and its
  -0.235 m, -0.04 m and 0.115 m lower, upper and damper elevations. Clevis ears,
  bolts and tower braces are visible.
- Header ports reference the cylinder's bank-local head direction, with boxer
  exhaust ports facing down, V8 ports facing out/down and inline ports facing
  laterally. Each active exhaust bank gets distinct cubic primary routes with
  parallel rearward runs, separated by the actual visual tube diameter plus
  12 mm between lane centrelines beyond the bend. The primary OD uses the
  configured gas diameter plus 3 mm to approximate an exposed tube wall.
  The common collector has a perforated stadium-shaped inlet and a tapered
  chamber ending in the configured tail diameter. The collector length is
  selected using the configured volume and approximate average cross-sectional
  area, clamped to 0.12–0.23 m as a packaging assumption. Inline4 now has only
  the active bank's collector/tail. Mufflers extend rearwards from their
  upstream connections and have separate tapered end transitions. V-engine
  primary lanes descend inside the rear tower. A custom muffler is limited to
  available visual packaging space, and zero length draws an uninterrupted tail.
- Cast longitudinal engine/head rails, connected intake ports, crankcase
  windows, port flanges and bolts preserve inspection of the moving assembly.
  The transaxle has distinct case sections, a bellhousing flange, ribs and bolts.
  Three radiator frames retain their mounts on connected cradle sections.
  Hoses connect the centre and side cores to visible junctions and supported
  supply/return paths. Mounts are relocated onto the cradle as visual brackets.

### Reproduce

From the phase-1 checkout, using the existing portable toolchain:

    ./scripts/build.ps1 -ToolchainRoot 'C:/Users/Eric Tibratt/Documents/ChatGPT/Fluid Sim 3D/.tools' -BuildDirectory build/phase1 -Test
    $dir = (New-Item -ItemType Directory -Force captures/phase1-release).FullName
    $exe = (Resolve-Path build/phase1/kinetra_drive.exe).Path
    foreach ($preset in @('boxer6','v8','inline4','inline6','v8-single-intake')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds 6 --threads 10 --camera engine --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $dir "$preset.bmp"),(Join-Path $dir "$preset.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $preset" }
    }
    python scripts/validate_vehicle_geometry.py captures/phase1-release

The checker validates captures at 1434 x 869, at least 55 FPS, the expected
primary and collector counts, a minimum of 2 mm between primary surfaces and
a bend radius of at least 1.5 visual tube radii. Clearance uses the closest
distance between the sampled centreline segments within each exhaust group,
minus the primary diameter. Bend radius is calculated from cubic derivatives
at 65 parameter samples per bend. These are engineering-visualization
regression tolerances, not OEM manufacturing requirements or a global
collision certificate. Wheel pose tolerances are 10 micrometres, 0.001 degrees
steer and 0.001 degrees camber.

### Final six-second CPU renderer captures

| Preset | Primaries / collectors | Minimum gap mm | Minimum bend radius mm | FPS | Physics factor | Starved blocks |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| V8 | 8 / 2 | 9.00 | 53.35 | 60.00 | 0.999 | 5 |
| V8 single intake | 8 / 2 | 9.00 | 53.35 | 59.99 | 0.979 | 30 |
| Boxer6 | 6 / 2 | 4.35 | 55.21 | 58.70 | 1.000 | 0 |
| Inline4 | 4 / 1 | 11.53 | 46.34 | 59.99 | 1.000 | 0 |
| Inline6 | 6 / 2 | 11.43 | 46.08 | 60.00 | 1.000 | 0 |

All five pass the geometry checker. Maximum wheel centre error was 2.34
micrometres. A separate three-second, four-worker intermediate set at
captures/phase1-views includes front, chase and orbit views. The intermediate
views and final engine captures were inspected for cabin cross-member
continuity, chassis mounts and radiator packaging. The first four-worker
baseline (captures/phase1-before) experienced variable CPU load including
starved audio. The first release run had a V8 frame-time spike and two
1 x 1 client areas. The three invalid performance/capture cases were rerun
successfully (captures/phase1-release-retry). The final results show average
58.7�60 FPS and P99 frame time 19.8�40.9 ms. The V8 and V8 single-intake
reported 5 and 30 starved audio blocks respectively during concurrent host
work. The previous intermediate six-second V8 capture reported zero
starvation. A controlled isolated performance comparison remains outstanding.
No audio code is part of this checkpoint.

CPU CTest on the identical core revision: engine_operations passed in
8.83 s. The initial validation run exceeded a 180 s timeout while producing
normal metrics; the repeat with a 720 s timeout passed in 242.55 s.
The final renderer rebuilt successfully. CUDA was not built or tested for
this renderer-only checkpoint.

### Remaining limitations

No full solid-intersection solver or factory CAD is available. The frame
does not represent a validated crash structure, the exhaust package is
schematic rather than measured and the visual manifold grouping on the
inline-six uses opposite sides for the model's two logical groups. The
clearance measurement checks primary pairs within a group, not the
primary-to-chassis, cooling, or suspension envelopes. Custom engine layouts
with larger bores, tube diameters or different cylinder counts require a fresh
visual clearance review. The visual tube geometry is deliberately independent
of the CFD and acoustics model; calibrated routing and equal-length targets
would need measured dimensions. The cooling routing, cast engine/transmission
forms, and joints are reduced-detail representations.

## Coordinator integration verification (2026-12-19)

- Merged `codex/vehicle-geometry-phase1` (`4998ab1`) into `master` as `be44e12`; only `src/drive_desktop.cpp`, `VEHICLE_VISUALS.md` and `scripts/validate_vehicle_geometry.py` changed, with no engine/audio/vehicle-physics code changes.
- CPU `scripts/build.ps1 -Test`: **2/2 passed** (`validation` 261.25 s, `engine_operations` 7.73 s).
- CUDA `scripts/build.ps1 -Cuda -Test -Install`: **4/4 passed** (`validation` 171.84 s, `engine_operations` 7.48 s, `cuda_parity` 0.21 s, `cuda_engine_conservation` 11.28 s); installed combined `out/` release binaries including the refined vehicle geometry.
- V8 zero-load `start` trace (2.4 s, 4 threads): `3,963,205` bytes, SHA-256 `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F` - unchanged.
- Fresh five-preset six-second engine-camera captures in ignored `captures/phase1-integration/` pass `scripts/validate_vehicle_geometry.py`: V8 `8/2` primaries/collectors, gap `9.00 mm`, bend `53.35 mm`; V8 single `8/2`, `9.00 mm`, `53.35 mm`; boxer6 `6/2`, `4.35 mm`, `55.21 mm`; inline4 `4/1`, `11.53 mm`, `46.34 mm`; inline6 `6/2`, `11.43 mm`, `46.08 mm`; all `59.99-60.01 FPS`, zero error, audio default logs `audio_gate=state audio_propagation=path`.
- Performance caveat: V8 engine-camera captures on this shared host reported physics pacing `0.932-0.939x` and `96-97` starved audio blocks, while V8 single-intake, boxer6, inline4 and inline6 reported `1.000x` and `0` starved; the geometry checker still passed. Recheck V8 desktop pacing in an isolated session before treating it as a geometry/performance regression.
- Default acoustic chain remains the conservative legacy-anchored preset (`audioDefaultOptions()`); geometry work is visual-only and does not alter the CFD pipe network or acoustic routing.

## Phase 0 renderer-independent visual model extraction (2026-12-19)

The exposed vehicle geometry builders were extracted from `src/drive_desktop.cpp`
into the renderer-independent `kinetra::visual` module in
`include/kinetra/vehicle_visual_model.hpp` and `src/vehicle_visual_model.cpp`
(compiled into `kinetra_core`, no OpenGL or Windows dependency).
`VisualEngineInfo`, `VisualPartDescriptor`, `VehicleVisualMetrics`,
`VehicleVisualStaticMeshes`, the visual math/`Builder`/`Color` types,
`vehicleVisualMaterialIds()`, `makeVisualEngineInfo()`,
`vehicleVisualPartDescriptors()`, `buildVehicleVisualStatic()` and
`buildVehicleVisualDynamic()` are public CPU-side APIs; `drive_desktop.cpp`
only uploads the resulting vertex buffers and logs the new metrics.

### Part, material and build contract

- The material IDs are `aluminium`, `cast_aluminium`, `cast_iron`, `steel`,
  `stainless_exhaust`, `titanium`, `rubber`, `carbon_fibre`, `bronze`,
  `chrome`, `glass`, `paint_clearcoat`, `ceramic_brake` and `heat_wrap`
  (14 IDs). Every part descriptor's material must be one of these.
- Part descriptors carry a unique `id`, an empty or resolved `parent`, a
  pivot and axis in chassis-local SI units, and an `animated` flag. Engine
  piston/rod/cam/valve/runner/header descriptor counts follow
  `info.count` (two cams and two valves per cylinder). The default AWD V8 has
  123 descriptors; RWD omits the propshaft (120 descriptors) and FWD omits
  the rear two halfshafts (121 descriptors); AWD has four halfshafts, while
  RWD and FWD have two driven halfshafts.
- `buildVehicleVisualStatic()` produces deterministic opaque, transparent,
  wheel, tire and caliper buffers plus header clearance, minimum bend radius,
  primary and collector counts and wheel-pose metrics. Two builds on the same
  configuration produce identical vertex counts, identical vertex bytes
  (`memcmp`) and identical header metrics.
- `buildVehicleVisualDynamic()` consumes `VehicleState`, `EngineState`,
  `Track::Surface` and visual wheel angles. It reports wheel-center,
  steering and camber errors, upright/wheel transforms and contact normals;
  wheel transforms respond to changed visual wheel angles.

### Validation and measurements

- New CTest target `kinetra_visual_tests` (`tests/visual_model.cpp`, test
  name `visual_model`) receives the `configs` directory and checks all five
  engine presets (`v8`, `v8-single-intake`, `boxer6`, `inline4`, `inline6`)
  across AWD/RWD/FWD using `loadConfig`, `geometry`,
  `makeVisualEngineInfo`, `defaultDrivePreset` and `loadDrivePreset`. It
  validates required part IDs, uniqueness, parent resolution, finite
  pivots/axes, material membership, cylinder descriptor counts, layout
  propshaft/halfshaft rules, deterministic static builds, finite vertex data,
  header clearance `> 2 mm` (all presets are `>= 4.35 mm`), bend radius,
  preset primary/collector counts `8/2, 8/2, 6/2, 4/1, 6/2`, non-empty
  builders, dynamic wheel tolerances and wheel-transform angle response.
  Targeted run: 15/15 preset/layout combinations passed in 1.47 s.
- CPU build/tests:
  `./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release`
  passed **4/4** (`validation` 211.86 s, `vehicle_physics` 1.49 s,
  `visual_model` 1.47 s, `engine_operations` 6.96 s; total 221.79 s).
- Zero-load trace parity:
  `build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase0-zero-load.csv`
  produced `3,963,205` bytes, SHA-256
  `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`.
- Five three-second, ten-thread engine-camera autopilot captures in
  `captures/phase0-verified` pass `python scripts/validate_vehicle_geometry.py captures/phase0-verified`.
  Header clearance/bend/primaries/collectors match `captures/phase0-baseline`
  exactly for all five presets: V8 and V8 single `9.00 mm` / `53.35 mm`
  `8/2`; boxer6 `4.35 mm` / `55.21 mm` `6/2`; inline4 `11.53 mm` /
  `46.34 mm` `4/1`; inline6 `11.43 mm` / `46.08 mm` `6/2`. Captures at
  60.34–60.39 FPS, physics `0.9998–1.000x`, zero audio starvation.
  New log fields: parts 123/123/107/88/107, materials 14 for all, static
  vertices 250656/248976/199344/143784/191760, wheel 13620, tire 23184,
  caliper 864.
- Checker note: part and static-vertex counts scale with cylinder count, so
  the literal V8 `>= 100` parts and `> 200000` static vertices thresholds
  cannot hold for boxer6/inline4/inline6. The validator keeps those exact
  bounds for V8/V8-single-intake and uses cylinder-aware bounds for the
  smaller presets (`>= 100` parts and `> 190000` static vertices for
  boxer6/inline6; `>= 80` and `> 140000` for inline4), while material/wheel/
  tire/caliper bounds remain uniform. Logs without the new fields remain
  accepted for backward compatibility.

## Shared detail/material library and LOD framework (Phase 1, 2026-12-19)

This Phase 1 adds a renderer-independent shared library on top of the Phase 0
extraction. The new module is `include/kinetra/vehicle_visual_library.hpp` /
`src/vehicle_visual_library.cpp` (compiled into `kinetra_core`, no OpenGL or
Windows dependency). The vehicle geometry remains deterministic, code-generated
and SI/chassis-local; no external assets or textures were added and no
physics, tire, track, engine/ECU or audio code changed.

### Library, palette and LOD

- **Material palette:** `vehicleVisualMaterialPalette()` is the single source
  for the 14 named material IDs in the same order as
  `vehicleVisualMaterialIds()`: `aluminium`, `cast_aluminium`, `cast_iron`,
  `steel`, `stainless_exhaust`, `titanium`, `rubber`, `carbon_fibre`, `bronze`,
  `chrome`, `glass`, `paint_clearcoat`, `ceramic_brake`, `heat_wrap`.
  `vehicleVisualMaterialColor(id)` performs the central PBR lookup and returns
  a finite neutral fallback for unknown IDs; `isVehicleVisualMaterial(id)` and
  `vehicleVisualMaterialColorOr(id, fallback)` expose validation and explicit
  fallback. The main geometry blocks in `vehicle_visual_model.cpp` now obtain
  frame alloy/cast nodes, engine/transmission castings, steel shafts/fasteners,
  stainless exhaust, heat wrap, rubber tires/hoses/boots, bronze bushings and
  valves, chrome tips/hub hardware, carbon-fibre dark trim, ceramic-red
  calipers and aluminium machined/piston surfaces from this palette.
- **Detail helpers:** generic deterministic `visual::Builder` helpers provide
  hex/rounded bolts with optional washers, bolt circles, annular rings, lathed
  profiles, bolted flanges (one/both faces), pipe clamps with tabs, weld
  collars, grooved pulleys, vented brake rotors, triangular gussets, oriented
  cast rib sets and basis matrices. All operate in builder-local coordinates,
  respect `Builder::model`, use bounded segment counts and add no external data.
- **LOD:** `VehicleVisualLod { full, reduced, minimal }` and
  `vehicleVisualLodSettings()` control detail density (`1.0 / 0.6 / 0.3`),
  bolt sides, washers, small fasteners/clamps, segments, rib counts and rotor
  vanes. `src/drive_desktop.cpp` maps `GraphicsQuality`: `low -> minimal`,
  `medium -> reduced`, `high/ultra -> full`; the selected LOD is passed to both
  the static and dynamic vehicle builders (the existing 4-/9-argument APIs
  remain backward-compatible full-LOD overloads) and logged as `visual_lod=`.
- **Applied detail:** frame gusset/flange plates and tower/damper bolts, clevis
  and wishbone pivot bolt heads, cross-member node bolts, radiator hose clamps
  and weld collars; engine crankcase rail bolts, cast ribs, intake port clamps,
  exhaust port flange bolts/weld collars, intake plenum ribs and a grooved front
  crank pulley with centre bolt; transaxle/differential cast ribs and bolted
  output/propshaft flanges with the bellhousing bolt circle; vented rotor
  plates/vanes, hub/lug/rotor fasteners and caliper mounting bolts in the shared
  wheel/caliper meshes; dynamic flywheel bolt/groove rings, spring retainers,
  damper weld collars, wishbone pivot bolts and LOD-scaled spring helix detail;
  exhaust collector/tail weld collars, tail clamps and muffler hanger bolts.
  Primary header centrelines, collector dimensions and header metric
  calculations were not changed.

### Validation and measurements

- **CTest `visual_model`** (`tests/visual_model.cpp`): added palette
  order/lookup/fallback validation, LOD monotonic helpers, direct helper-mesh
  finite/deterministic/non-increasing checks, and full/reduced/minimal static
  builds for all 5 engine presets x 3 drive layouts (15 combinations):
  deterministic byte-identical builds at each LOD, finite non-empty builders,
  unchanged header clearance/bend/primary/collector metrics across LOD, and
  non-increasing static/wheel/tire/caliper vertex counts (static and wheel
  strictly decreasing). Passed in **3.64 s**.
- **CPU build/tests:**
  `./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release`
  passed **4/4** (`validation` 200.62 s, `vehicle_physics` 1.42 s,
  `visual_model` 3.64 s, `engine_operations` 6.98 s; total 212.67 s).
- **Zero-load parity:** `build/release/kinetra_cli.exe --config configs/v8.json
  --scenario start --seconds 2.4 --threads 4 --trace captures/phase1-zero-load.csv`
  produced `3,963,205` bytes, SHA-256
  `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`
  (unchanged).
- **Geometry captures:** three-second, ten-thread engine-camera autopilot
  captures (`--autopilot --hide-dyno --hide-gauges`) in ignored
  `captures/phase1-library/` all pass
  `python scripts/validate_vehicle_geometry.py captures/phase1-library` at
  **60.28-60.35 FPS**, physics `0.9998-1.000x`, zero audio starvation, empty
  errors. Header metrics are unchanged: V8 `8/2` gap `9.00 mm` bend
  `53.35 mm`; V8 single-intake `8/2` `9.00`/`53.35`; boxer6 `6/2`
  `4.35`/`55.21`; inline4 `4/1` `11.53`/`46.34`; inline6 `6/2`
  `11.43`/`46.08`. Full-LOD static/wheel/tire/caliper vertex counts:
  V8 AWD `314556/14676/23184/1920`; V8 single-intake `312876/14676/23184/1920`;
  boxer6 `259116/14676/23184/1920`; inline4 `197988/14676/23184/1920`;
  inline6 `251532/14676/23184/1920`; part counts remain
  `123/123/107/88/107` and materials `14`.
- **LOD vertex budgets (V8 AWD):** static opaque+transparent
  `314556 (full) / 189516 (reduced) / 138612 (minimal)`; wheel
  `14676 / 10392 / 7632`; caliper `1920 / 1152 / 768`; tire unchanged
  `23184`. A medium-quality V8 orbit capture logged `visual_lod=reduced`,
  `visual_static_vertices=189516`, `61.41 FPS`, empty error.
- **Non-engine view:** four-second V8 orbit and chase captures in ignored
  `captures/phase1-library-views/` passed inspection/log checks:
  `60.25 / 60.25 FPS`, physics `0.99982 / 0.99845x`, zero audio starvation,
  empty error, `visual_lod=full`, wheel-centre error `1.4e-6 m`.

### Reproduce

    ./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release
    build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase1-zero-load.csv
    Get-FileHash captures/phase1-zero-load.csv -Algorithm SHA256
    $dir = (New-Item -ItemType Directory -Force captures/phase1-library).FullName
    $exe = (Resolve-Path 'build/release/kinetra_drive.exe').Path
    foreach ($preset in @('v8','v8-single-intake','boxer6','inline4','inline6')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera engine --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $dir "$preset.bmp"),(Join-Path $dir "$preset.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $preset" }
    }
    python scripts/validate_vehicle_geometry.py captures/phase1-library

### Caveats

The detail library is a visual approximation: it has no global
solid-intersection check, and added collars/bolts are placed on existing
casing, tube and bracket surfaces using the existing schematic packaging
dimensions. The reduced/minimal LODs deliberately omit small fasteners,
washers and hose clamps and lower tube/rib/rotor segment counts; full quality
(high/ultra) keeps all detail. Header clearance/bend/primary/collector checks
remain per-engine-group visual regressions, not OEM manufacturing or full
vehicle collision certificates.

## Engine bay and engine visual overhaul (Phase 2, 2026-12-19)

Phase 2 enriches the exposed engine bay for all five presets (`v8`,
`v8-single-intake`, `boxer6`, `inline4`, `inline6`) while keeping the existing
animated internals, cutaway character and exact header primaries/collectors.
All geometry remains deterministic, code-generated, SI/chassis-local and
renderer-independent in `src/vehicle_visual_model.cpp` using the Phase 1
material palette and LOD helpers. No physics, tire, track, engine/ECU or audio
code changed and no external assets/textures were added.

### Geometry additions and consistency rules

- **Lower crankcase/oil pan:** cast side skirts with cast ribs, transverse
  main-bearing webs/caps with side fasteners on `info.count + 1` stations, a
  shallow dry-sump-shaped pan with lower bulge, flange rails, fastener rows,
  bottom/side ribs, bronze drain plug and dipstick tube; all kept below the
  crank centreline so the moving crank/pistons/rods remain visible.
- **Sectional heads/valve covers:** per-cylinder gasket plate, thin deck
  flange, two side casting walls, end ribs, outer cast ribs and machined
  valve-cover perimeter rails with bolts; the central valve/cam cutaway stays
  open. Bank frames use `bankAngleCyl`, `cylinderBank` and `station` so V,
  boxer and inline layouts keep consistent scale/style.
- **Intake:** plenum(s) with perimeter end frames, corner bolts, top/side cast
  ribs; individual runners with existing head clamps; throttle body/neck with
  flange rings, bolts, actuator housing and animated butterfly plate; hose
  with two pipe clamps; airbox with cast lid, corner bolts and ribs; fuel rail
  per active bank with end fittings and one injector per cylinder.
- **Exhaust attachment detail:** per-cylinder port flange ring around the
  existing bolt pair and weld collar; collector tail flange with bolts; extra
  tail pipe clamp; muffler inlet flange, weld collars and existing straps;
  tailpipe tip clamps. Header primary centreline routes, collector geometry
  and header metrics were not changed.
- **Accessories/mounts/flywheel:** harmonic damper ring and trigger wheel on
  the grooved crank pulley; water-pump body/neck/flange and grooved pulley;
  alternator housing/ribs/terminal/grooved pulley; accessory bracket; rear
  starter motor/solenoid/bracket; serpentine belt meshed as a convex-hull
  ribbon around crank/water-pump/alternator pulleys; reinforced engine and
  transaxle mounts with isolator rings and bolts. Dynamic geometry adds
  rotating crank/alternator/water-pump pulley timing marks and bolt circles
  (crank, crank-radius/accessory-radius ratios), throttle plate angle from
  `engine.throttle`, and a rotated flywheel ring gear, pressure-plate bolt
  circle and clutch fasteners. `VisualEngineLayout` shares all anchor
  coordinates between static, dynamic and descriptor code.
- **Descriptors:** new stable part IDs include `engine_crankcase`,
  `engine_oil_pan`, `engine_oil_drain_plug`, `engine_dipstick`,
  `engine_main_cap_<k>` (0..count), `engine_head_<i>`,
  `engine_valve_cover_<i>`, `engine_fuel_rail_<bank>`,
  `engine_fuel_injector_<i>`, `engine_intake_plenum_<p>`,
  `engine_throttle_body_<b>`, `engine_throttle_plate_<b>` (animated),
  `engine_airbox_<b>`, `engine_alternator`, `engine_pulley_alternator`
  (animated), `engine_water_pump`, `engine_pulley_water_pump` (animated),
  `engine_pulley_crank` (animated), `engine_drive_belt`, `engine_starter`,
  `engine_accessory_bracket`, `engine_flywheel_ring` (animated),
  `bellhousing_bolt_circle`, `engine_mount_left/right`,
  `transaxle_mount_left/right`, `exhaust_flange_<i>`,
  `exhaust_clamp_<b>`, `exhaust_muffler_clamp_<b>` and
  `exhaust_tail_clamp_<b>`. All IDs are unique, parents resolve, materials
  are palette IDs, pivots/axes are finite and existing IDs/parents remain
  valid.
- **LOD:** bolts/washers/clamps, ribs, round-part segments, belt/pulley
  profiles and flywheel ring teeth scale through `VehicleVisualLod`; small
  fasteners/washers/clamps are omitted at minimal.

### Validation and measurements

- **CTest `visual_model`** (`tests/visual_model.cpp`) now also checks all new
  required IDs, cylinder/bank/branch-dependent descriptor counts, animated
  axes for pulleys/throttle/flywheel, deterministic dynamic builds, dynamic
  LOD non-increasing vertex counts, throttle/engine-angle animation response,
  and preset scaling (V8 vs single-intake V8/boxer6/inline4/inline6).
- **CPU build/tests:**
  `./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release`
  passed **4/4** (`validation` 198.69 s, `vehicle_physics` 1.45 s,
  `visual_model` 4.39 s, `engine_operations` 6.94 s; total 211.49 s).
- **Zero-load parity:** `build/release/kinetra_cli.exe --config configs/v8.json
  --scenario start --seconds 2.4 --threads 4 --trace captures/phase2-zero-load.csv`
  produced `3,963,205` bytes, SHA-256
  `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`
  (unchanged).
- **Five-preset engine captures** (3 s, 10 threads, autopilot, engine camera,
  `--hide-dyno --hide-gauges`) in ignored `captures/phase2-engine/` all pass
  `python scripts/validate_vehicle_geometry.py captures/phase2-engine` with
  exact Phase 0/1 header metrics: V8 & V8 single `8/2` `9.00 mm`/`53.35 mm`;
  boxer6 `6/2` `4.35`/`55.21`; inline4 `4/1` `11.53`/`46.34`; inline6 `6/2`
  `11.43`/`46.08`. FPS `60.34-60.37`, physics `0.9998-1.000x`, zero audio
  starvation, empty errors. Full-LOD static vertices
  V8/V8-single/boxer6/inline4/inline6: `382164/375084/322260/244524/314676`;
  wheel `14676`, tire `23184`, caliper `1920`; parts
  `197/194/171/135/171`; materials `14`.
- **LOD budgets (AWD full/reduced/minimal):** static
  V8 `382164/216144/151152`; V8 single `375084/212868/149340`; boxer6
  `322260/181980/127704`; inline4 `244524/136584/95880`; inline6
  `314676/177396/124320`. Wheel `14676/10392/7632`, caliper
  `1920/1152/768`, tire unchanged `23184`. Dynamic V8 AWD
  `57900/41532/36420`.
- **V8 views:** 4 s orbit/chase captures in ignored
  `captures/phase2-engine-views/` logged `60.26/60.23 FPS`, physics
  `0.99941/0.99984x`, zero audio starvation, empty errors,
  `visual_lod=full`.

### Reproduce

    ./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release
    build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase2-zero-load.csv
    Get-FileHash captures/phase2-zero-load.csv -Algorithm SHA256
    $dir = (New-Item -ItemType Directory -Force captures/phase2-engine).FullName
    $exe = (Resolve-Path 'build/release/kinetra_drive.exe').Path
    foreach ($preset in @('v8','v8-single-intake','boxer6','inline4','inline6')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera engine --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $dir "$preset.bmp"),(Join-Path $dir "$preset.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $preset" }
    }
    python scripts/validate_vehicle_geometry.py captures/phase2-engine

### Caveats

Accessory housings sit ahead of the front pulley plane so they do not cover
the exposed valvetrain; the belt is a convex-hull ribbon approximation of
the pulley layout and accessory rotation uses simple radius ratios, not a
separate belt-slip model. Geometry placement remains schematic reduced-order
visual packaging with no global collision/interference solver; the very small
boxer6 primary gap (`4.35 mm`) and wheel-clearance details require visual
review after any custom preset change. The first parallel zero-load + V8
capture run experienced host CPU contention (physics `0.91x`, 27 starved
audio blocks); the isolated V8 rerun above passed at `60.36 FPS`, `1.000x`
and zero starvation.

## Chassis, suspension, steering and brake visual overhaul (Phase 3, 2026-12-19)

Phase 3 enriches the exposed open-chassis structure, suspension/steering and
brake/wheel hardware consistently for all five presets across AWD/RWD/FWD.
All geometry remains deterministic, code-generated, SI/chassis-local and
renderer-independent in `src/vehicle_visual_model.cpp`; two new shared detail
helpers (`addBoltRow`, `addThreadedCollar`) were added to
`include/kinetra/vehicle_visual_library.hpp` / `src/vehicle_visual_library.cpp`.
No physics, tire, track, engine/ECU or audio code changed, no third-party
assets/textures were added, and the tire mesh is unchanged.

### Geometry additions

- **Frame/chassis:** extruded aluminium side sills now carry top/bottom flange
  seams, outer face seam ribs, corner gusset plates, three mounting brackets
  per side, LOD-scaled top/inner bolt rows and reinforced jacking-point pads
  with recessed rubber pads. Front/rear cradle nodes add flange seams, nodal
  gusset plates, outboard pickup/bumper brackets, cradle-top bolt rows,
  under-cradle diagonal cross-braces with bolted clevises, rear toe-link
  brackets and reinforced damper towers (lower collar, 8-bolt circle, four
  radial fins, brace clevises). Front and rear strut-tower braces span the
  towers with a center adjuster collar/weld collar. The floor adds a bolted
  center-tunnel deck/access panel, tunnel stiffening ribs, floor flange seams,
  inner/outer bolt rows, longitudinal/cross stiffening ribs and underbody
  cutaway crossmembers with gussets/bolts. The firewall/bulkhead is a stepped
  cutaway wing plate with bolted header flange, stamped grommeted circular
  ports/holes, plate ribs and engine-side rivet/bolt rows around an open
  center so the engine remains visible. Front and rear tow hooks have bolted
  backing plates, forged stems and eyes.
- **Steering:** front rack housing with cast ribs, end caps, rubber mounting
  bushings, clamp boxes and cradle brackets; ribbed rubber bellows boots with
  clamps; rear toe-link pivots with mounting brackets; column pinion housing,
  lower and upper universal joints (cross yokes and bolts), splined
  intermediate shaft with LOD-scaled rings, support bearing/bracket tied to
  the toe cross-member, upper column tube with clamp and a cabin steering
  wheel (rim, three spokes, hub, center bolt). Dynamic tie rods gain inner
  rack ball cups/boots/clamps, threaded mid adjusters with lock rings, outer
  ball-joint boots and nuts for all four corners.
- **Suspension:** moving wishbones add forged A-arm web gussets, inner pivot
  cup/bushing sleeve rings around the clevis bolts, outer ball-joint cups,
  rubber dust boots and castle nuts. Uprights add knuckle hub carriers,
  bearing housings with bearing caps/bolt circles/cast ribs, outboard hub
  rings, ABS sensor bodies/bolts and flexible sensor cables to chassis-side
  anchors. Coilovers add lower eye cross-bolts, lathed threaded damper-body
  sleeves, adjuster collars, spring-seat lips and retainers, rubber bump
  stops, top-mount isolator plates and bolt circles while keeping the exact
  existing lower-arm/tower attachment points. Front and rear anti-roll bars
  are built in the dynamic builder from the actual lower-arm attachment
  points: torsion bars pass through chassis-fixed rubber bushings/clamps on
  pedestal brackets, with corner bends, arms, rod-end spheres, drop-link
  adjuster rings and lower-arm bolts following wheel height/suspension state.
- **Brakes/wheels:** caliper mesh adds a bridge arch with ribs and bolts, two
  brake pads with backing plates, top bleed nipple, banjo fitting/bolt and a
  curved rubber hose stub; calipers remain attached to the upright transform
  and do not spin. The shared wheel mesh adds rotor hat flange rings, hat
  bolt circles, inner/outer rotor face slot/dimple detail (LOD-scaled) and
  center-cap/hub trim rings while keeping the existing vented rotor, hub, lug
  and retaining-screw hardware and the independent wheel/caliper meshes.
  Dynamic flexible brake hoses connect each caliper stub to chassis hard
  lines; static hard lines route from a firewall junction block to all four
  corners with clips and body-side fittings. Wheel/caliper local meshes are
  still cached and separate, and the tire mesh is unchanged (`23184`).

### Part descriptors

All existing IDs/parents remain valid. New stable IDs include:

- Chassis: `frame_sill_left/right`, `frame_sill_flange_left/right`,
  `frame_sill_bolt_rows`, `frame_floor_tunnel`, `floor_underbody_left/right`,
  `floor_crossmember_front/rear`, `bulkhead_firewall_plate`,
  `bulkhead_firewall_ports`, `bulkhead_firewall_bolts`,
  `frame_strut_brace_front/rear`, `frame_cross_brace_front/rear`,
  `frame_tow_point_front/rear`, `brake_line_junction`, and per-corner
  `frame_cradle_bracket_<c>`, `frame_damper_tower_<c>`,
  `frame_jack_point_<c>` (`<c>` = `fl/fr/rl/rr`).
- Steering/suspension: `steering_rack_housing`,
  `steering_rack_boot_fl/fr`, `steering_universal_joint_rack`,
  `steering_column_shaft`, `steering_universal_joint_cabin`,
  `steering_column_tube`, `steering_wheel`, `anti_roll_bar_front/rear`,
  `anti_roll_bushing_front/rear`, `anti_roll_bar_mount_front/rear`, and
  per-corner `wishbone_pivot_upper/lower_<c>`,
  `wishbone_ball_joint_upper/lower_<c>`, `upright_hub_carrier_<c>`,
  `hub_bearing_cap_<c>`, `abs_sensor_<c>`, `abs_sensor_cable_<c>`,
  `coilover_body/collar/spring_seat/bump_stop/top_mount_<c>`,
  `steering_tie_rod_end_<c>`, `steering_tie_rod_adjuster_<c>`,
  `anti_roll_drop_link_<c>`.
- Brakes/wheels: per-corner `brake_line_<c>`, `brake_hose_<c>`,
  `caliper_pads_<c>`, `caliper_bolts_<c>`, `caliper_bleed_<c>`,
  `rotor_hat_<c>`, `rotor_retaining_screws_<c>`, `wheel_hub_<c>`,
  `wheel_lug_nuts_<c>`, `wheel_center_cap_<c>`.

Descriptors carry resolved parents, palette materials, finite pivots/axes,
animated flags and valid rotation axes for rotating pivots/rotor/wheel parts.
Counts: V8/V8-single/boxer6/inline4/inline6 AWD = **347/344/321/285/321**
parts (AWD minus 3 for RWD propshaft/2 halfshafts and minus 2 for FWD rear
halfshafts); materials **14**.

### LOD and vertex counts

Full LOD static vertices (opaque+transparent) V8/V8-single/boxer6/inline4/
inline6: **507276/500196/447372/369636/439788**; wheel **23508**, tire
**23184**, caliper **4152**. LOD static (full/reduced/minimal): V8
`507276/262020/173664`; V8 single `500196/258744/171852`; boxer6
`447372/227856/150216`; inline4 `369636/182460/118392`; inline6
`439788/223272/146832`. Wheel LOD `23508/14520/10836`; caliper
`4152/2376/1740`; tire unchanged `23184`. Dynamic V8 AWD LOD
`137268/77244/59436`. New fasteners/washers/bolt rows/clamps, threaded
collar ridges, ribs, slot details, boots and segment counts all reduce
through the shared LOD settings; small fasteners are omitted at minimal LOD.

### Validation and measurements

- **CTest `visual_model`** (`tests/visual_model.cpp`) now also requires the new
  static and per-corner part IDs, explicitly checks selected parent chains,
  validates animated rotation axes for wishbone pivots/rotor/wheel/ARB drop
  links, checks chassis roots are static, covers `addBoltRow`/
  `addThreadedCollar` in the helper mesh, and asserts the exact Phase 0
  header clearance/bend metrics per preset at every LOD
  (`9.00/53.35`, `9.00/53.35`, `4.35/55.21`, `11.53/46.34`, `11.43/46.08` mm)
  while retaining strict wheel/tire/caliper LOD checks, deterministic builds,
  wheel center error `< 1e-5` (actual `1.49e-8`) and steer/camber error
  `< 0.001 rad` (actual `0`).
- **CPU build/tests:**
  `./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release`
  passed **4/4** (`validation` 201.35 s, `vehicle_physics` 1.44 s,
  `visual_model` 5.84 s, `engine_operations` 7.03 s; total 215.67 s).
- **Zero-load parity:** `build/release/kinetra_cli.exe --config configs/v8.json
  --scenario start --seconds 2.4 --threads 4 --trace captures/phase3-zero-load.csv`
  produced `3,963,205` bytes, SHA-256
  `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`
  (unchanged).
- **Five-preset engine captures** (3 s, 10 threads, autopilot, engine camera,
  `--hide-dyno --hide-gauges`) in ignored `captures/phase3-chassis/` all pass
  `python scripts/validate_vehicle_geometry.py captures/phase3-chassis`:
  `60.29-60.38 FPS`, physics `0.99964-1.000x`, zero audio starvation, empty
  errors; exact Phase 0/1 header metrics/gaps/bends and primaries/collectors
  (`8/2, 8/2, 6/2, 4/1, 6/2`); visual model logs match the counts above.
  Engine-camera images were visually inspected: the firewall cutaway, floor
  tunnel, side sills, steering wheel and suspension/ARB additions keep the
  engine, headers, intake and exhaust clearly visible.
- **V8 views:** 4 s orbit/chase captures in ignored
  `captures/phase3-chassis-views/` logged `60.26/60.26 FPS`, physics
  `0.99911/0.99983x`, zero audio starvation, empty errors, `visual_lod=full`,
  wheel-center error `1.4e-6 m`.

### Reproduce

    ./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release
    build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase3-zero-load.csv
    Get-FileHash captures/phase3-zero-load.csv -Algorithm SHA256
    $dir = (New-Item -ItemType Directory -Force captures/phase3-chassis).FullName
    $exe = (Resolve-Path 'build/release/kinetra_drive.exe').Path
    foreach ($preset in @('v8','v8-single-intake','boxer6','inline4','inline6')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera engine --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $dir "$preset.bmp"),(Join-Path $dir "$preset.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $preset" }
    }
    python scripts/validate_vehicle_geometry.py captures/phase3-chassis

### Caveats

The new chassis/suspension/brake detail is schematic reduced-order visual
packaging: there is no global solid-intersection/collision certificate and
hardware dimensions (brackets, bushings, pad/rotor slots, steering wheel
placement, firewall ports, ARB geometry) are visual engineering approximations
rather than factory CAD. The anti-roll bars/drop links are visual linkages
driven from the existing lower-arm/wheel poses; they do not add ARB physics or
modify the 14-DOF solver. The steering wheel and column are static visual
parts tied to the steering rack descriptor, not a new steering input model.
Full-LOD geometry increased (~+125k static vertices and ~+79k dynamic vertices
for V8 AWD), while capture performance remained at the 60 FPS pacing target on
this host; slower GPUs should rely on reduced/minimal LOD or lower quality.

## Driveline, wheel/brake hardware and exhaust visual overhaul (Phase 4, 2026-12-19)

Phase 4 enriches the exposed driveline/transmission, wheel/brake hardware and
exhaust system consistently across all five engine presets and AWD/RWD/FWD.
All geometry remains deterministic, code-generated, SI/chassis-local and
renderer-independent in `src/vehicle_visual_model.cpp`; it reuses the Phase 1
material palette and LOD/detail helpers (no new library helper was required).
Existing driveline kinematics/torque visuals and layout-specific part presence
rules are unchanged; header primary curves, collector dimensions and exact
header metrics are unchanged. No physics, tire, track, engine/ECU or audio code
changed, no third-party assets or textures were added, and the tire mesh is
unchanged (`23184` vertices). No `out/` binaries were installed or committed.

### Geometry additions

- **Driveline/transmission:** bellhousing radial cast ribs, bottom clutch
  inspection plate with bolts, clutch release lever/pivot bracket, clutch slave
  cylinder/pushrod and clamped hydraulic hose; split-case gearbox seam bolt
  rows along the casing top, sides and bottom; tail end cover with gasket seam,
  raised boss, bolt circle, radial cast ribs, fill plug and casing bottom drain
  plug; side-mounted oil filter/cooler canister with mounting band/bracket and
  two clamped cooler lines to casing fittings; lower transaxle torque reaction
  brace with rubber bushings/bolts; front/rear differential housing cast ribs,
  output seal rings/stub collars, bearing-cap blocks with bolt pairs, and
  layout-following front/rear differential covers, cover gasket/boss/bolt
  circles/ribs/fill or drain plugs (front cover only when front driven, rear
  cover only when rear driven); propshaft U-joint cross spiders with bearing
  caps/two-face flange bolts, splined slip-joint sleeve and rubber-insulated
  centre support bearing with bracket ears/bolts, omitted entirely for RWD;
  driven halfshafts get metal CV joint collars, LOD-scaled ribbed boots with
  large crimp clamps and small steel band clamps, splined outer stub collar and
  hub retaining nut, only on driven corners (AWD four, RWD/FWD two).
- **Wheels/tires/brakes:** the shared wheel mesh now has LOD-scaled rim barrel
  and face lip profiles with bead-seat steps, raised tapered ribs on each split
  spoke, spoke-root button bolts, protruding wheel studs behind the lug nuts,
  centre-cap trim rings and a rubber/chrome valve stem on both faces. The
  shared vented rotor adds LOD-scaled cross-drilled friction-face dimples to
  the existing hat rings, hat bolt circles, slots/retaining screws and internal
  vanes. The nonrotating caliper adds pad retainer pins, anti-rattle clip tabs
  and pad-edge backing tabs to the existing bridge/pads/bolts/bleed nipple/
  banjo/hose stub. The tire mesh is unchanged; wheel, tire and caliper remain
  separate cached buffers with unchanged rotation/steering/camber posing.
- **Exhaust:** header primary centrelines and `headerCollector()` geometry are
  untouched. Each primary gets collector-entry weld and heat-wrap sleeve
  collars on its straight lane; each active collector gets a six-ear inlet
  flange with bolts, a tail hanger arm with rubber isolator bushing/bolt, heat
  wrap on the tail, an outer-side lambda/O2 bung with hex nut/plug, clipped
  rubber cable/connector, resonator branch with LOD-scaled sides, root weld
  collar, crimp clamp, end fitting ring/bolt, two-face bolts on collector and
  muffler flange joints, muffler strap LOD segment scaling, and isolator
  bushings/bolts at both muffler hanger frame ends. Each outlet tip gets a
  rolled chrome lip ring; dynamic geometry adds a throttle-driven visual valve
  flap plate and shaft inside each outlet of each active bank (no flow/physics
  state modified).

### Part descriptors

All existing IDs and parents remain valid. New stable IDs include:

- Driveline: `bellhousing_ribs`, `bellhousing_clutch_slave`,
  `transaxle_case_seam_bolts`, `transaxle_case_end_cover`,
  `transaxle_cover_bolts`, `transaxle_fill_plug`, `transaxle_drain_plug`,
  `transaxle_oil_filter`, `transaxle_oil_cooler_line`,
  `transaxle_lower_brace`; layout-following `front_differential_cover`,
  `front_differential_cover_bolts`, `front_differential_fill_plug` (AWD/FWD)
  and `rear_differential_cover`, `rear_differential_cover_bolts`,
  `rear_differential_drain_plug` (AWD/RWD); AWD/FWD-only
  `propshaft_flange_rear/front`, `propshaft_ujoint_rear/front`,
  `propshaft_center_bearing`, `propshaft_slip_joint` (animated); per driven
  corner `cv_joint_inner/outer_<c>`, `cv_boot_inner/outer_<c>`,
  `cv_boot_clamp_inner/outer_<c>`, `cv_spline_<c>`, `cv_axle_nut_<c>`
  (`<c>` = `fl/fr/rl/rr`, all parented to `halfshaft_<c>` and animated).
- Wheels/brakes (all four corners): `wheel_rim_lip_<c>`, `wheel_spoke_<c>`,
  `wheel_spoke_bolts_<c>`, `wheel_studs_<c>`, `wheel_valve_<c>`,
  `rotor_vented_disc_<c>`, `rotor_drilled_<c>` (animated) and
  `caliper_retainer_pins_<c>` (static, parented to `caliper_<c>`).
- Exhaust: per cylinder `exhaust_primary_collar_<i>`,
  `exhaust_primary_wrap_<i>`; per active bank `exhaust_collector_flange_<b>`,
  `exhaust_collector_hanger_<b>`, `exhaust_collector_wrap_<b>`,
  `exhaust_o2_bung_<b>`, `exhaust_o2_cable_<b>`, `exhaust_resonator_<b>`,
  `exhaust_resonator_clamp_<b>`, `exhaust_muffler_hanger_<b>`,
  `exhaust_tip_rolled_<b>` and animated `exhaust_tail_valve_<b>_0/_1`
  (rotation axis Z).

AWD part counts V8/V8-single-intake/boxer6/inline4/inline6 are
**471/468/441/390/441**; materials **14**. Layout counts for V8 are AWD/RWD/FWD
**471/443/450** (AWD-FWD always 21 for rear driven corners plus rear diff
cover group; AWD-RWD always 28 for front driven corners, propshaft hardware
and front diff cover group).

### LOD and vertex counts

Full-LOD static vertices (opaque+transparent) V8/V8-single/boxer6/inline4/
inline6: **557964/550884/496908/408732/489324**. Shared wheel **30468**, tire
**23184** (unchanged), caliper **4488**. Static LOD (full/reduced/minimal): V8
`557964/283224/184854`; V8 single `550884/279948/183042`; boxer6
`496908/248340/160830`; inline4 `408732/198480/126576`; inline6
`489324/243756/157446`. Wheel LOD `30468/17934/11904`; caliper
`4488/2640/2004`; tire unchanged `23184/23184/23184`; dynamic V8 AWD
`149556/83580/62940` (RWD `141012/77844/58572`, FWD `141048/77880/58608`).
V8 static full layout counts are AWD/FWD/RWD `557964/548700/536340`. New
fasteners, washers, bolt rows/circles, clamps, ribs, drilled holes, boot ribs,
spoke/rim/rotor/valve/yoke segment counts all reduce through `VehicleVisualLod`;
small fasteners/clamps are omitted at minimal LOD.

### Validation and measurements

- **CTest `visual_model`** (`tests/visual_model.cpp`) now also requires the new
  driveline/exhaust/wheel/rotor/caliper part IDs, selected parent chains,
  animated rotation axes for propshaft/CV/wheel/rotor/tail-valve parts, static
  flags for caliper retainer pins, layout-specific presence of front/rear diff
  covers, propshaft hardware and driven-corner CV hardware, per-active-bank
  exhaust counts, per-cylinder primary collar/wrap counts, layout part-count
  differences (AWD-FWD 21, AWD-RWD 28), strict static/wheel/caliper/dynamic LOD
  reductions, and layout static/dynamic vertex ordering (AWD > FWD > RWD). It
  retains all strict Phase 0-3 checks: deterministic byte-identical builds,
  wheel-center error `< 1e-5` (actual `1.49e-8 m`), steer/camber error
  `< 0.001 rad` (actual `0`), and exact Phase 0 header metrics at every LOD
  (`9.00/53.35`, `9.00/53.35`, `4.35/55.21`, `11.53/46.34`, `11.43/46.08` mm
  gap/bend).
- **CPU build/tests:**
  `./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release`
  passed **4/4** (`validation` 199.88 s, `vehicle_physics` 1.43 s,
  `visual_model` 6.35 s, `engine_operations` 7.09 s; total 214.76 s).
- **Zero-load parity:** `build/release/kinetra_cli.exe --config configs/v8.json
  --scenario start --seconds 2.4 --threads 4 --trace captures/phase4-zero-load.csv`
  produced `3,963,205` bytes, SHA-256
  `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`
  (unchanged).
- **Five-preset engine captures** (3 s, 10 threads, autopilot, engine camera,
  `--hide-dyno --hide-gauges`) in ignored `captures/phase4-driveline/` all pass
  `python scripts/validate_vehicle_geometry.py captures/phase4-driveline`:
  `60.33-60.36 FPS`, physics `0.99984-1.000x`, zero audio starvation, empty
  errors; exact Phase 0/1 header gaps/bends and primaries/collectors
  (`8/2, 8/2, 6/2, 4/1, 6/2`). Engine/header/tail visibility was inspected in
  the engine and orbit crops: the firewall cutaway, engine bay and exhaust
  collectors remain unobstructed, with visible transaxle end cover, oil
  filter, rolled tips, O2 cable and detailed wheels.
- **V8 views:** 4 s orbit/chase captures in ignored
  `captures/phase4-driveline-views/` logged `60.04/60.09 FPS`, physics
  `0.99550/0.99486x`, zero audio starvation, empty errors, `visual_lod=full`,
  wheel-center error `1.4/1.4e-6 m`.
- **Host-contention note:** an initial parallel zero-load + capture run
  overlapped an unrelated leftover `out/kinetra_drive.exe` process and logged
  reduced FPS/physics pacing; clean sequential reruns reported above all meet
  the >=55 FPS, physics ~1, zero-starvation gates.

### Reproduce

    ./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release
    build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase4-zero-load.csv
    Get-FileHash captures/phase4-zero-load.csv -Algorithm SHA256
    $dir = (New-Item -ItemType Directory -Force captures/phase4-driveline).FullName
    $exe = (Resolve-Path 'build/release/kinetra_drive.exe').Path
    foreach ($preset in @('v8','v8-single-intake','boxer6','inline4','inline6')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera engine --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $dir "$preset.bmp"),(Join-Path $dir "$preset.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $preset" }
    }
    python scripts/validate_vehicle_geometry.py captures/phase4-driveline

### Caveats

Phase 4 geometry is schematic reduced-order visual packaging with no global
solid-intersection/collision certificate; bellhousing, gearbox covers, oil
filter/cooler lines, differential covers, propshaft joints/centre bearing,
CV boots/clamps, rim/spoke/rotor details and exhaust hangers/bungs/valves are
engineering approximations rather than factory CAD. Propshaft/gearbox internals
remain visual; the new tail flap plates animate only from `engine.throttle` for
presentation and do not alter engine, CFD, acoustic or driveline physics. Full
LOD adds ~50.7k static and ~12.3k dynamic vertices for V8 AWD (wheel +6.96k,
caliper +0.34k) and still held the 60 FPS pacing target on this host; slower
GPUs should use reduced/minimal LOD or lower quality. The tire mesh was left
unchanged to preserve its existing continuous tread/sidewall profile and
budget.
## Rendering finish, material response and post polish (Phase 5, 2026-12-19)

Phase 5 is a rendering-only finish pass over the existing exposed vehicle
model: it changes the shared material palette, scene lighting/environment,
near shadow fit/PCF, contact shading, post/tone-map settings and modest
orbit/chase camera framing. No geometry contracts, part IDs, header metrics,
wheel poses, LOD vertex counts, physics/tire/track/engine/ECU/audio behavior,
HUD layout, camera modes/controls or external assets changed. Only
`src/vehicle_visual_library.cpp` (palette values), `src/drive_desktop.cpp`
(shaders, contact patches, near shadow cascade, camera framing) and
`src/drive_graphics_post.hpp` (quality settings/bias) were edited; no
`out/` binary was installed or committed.

### Rendering and material changes

- **Shared palette (`vehicleVisualMaterialPalette()`):** satin neutral
  aluminium frame (`0.52/0.54/0.57`, rough `0.34`, metal `0.90`, clearcoat
  `0.10`), duller darker cast aluminium (`0.28/0.30/0.32`, rough `0.52`,
  metal `0.80`), dark gunmetal-like cast iron (`0.085/0.092/0.102`, rough
  `0.62`, metal `0.72`), neutral machined steel (`0.33/0.355/0.38`, rough
  `0.30`, metal `0.92`), heat-tinted satin stainless exhaust
  (`0.50/0.39/0.27`, rough `0.31`, metal `0.91`), titanium, dielectric
  rubber (`rough 0.90`) and now non-metallic dielectric heat wrap
  (`0.34/0.30/0.24`, rough `0.86`, metal `0.0`) so wrapped exhaust sections
  read as cloth rather than metal. Carbon fibre, bronze, chrome, glass,
  metallic clearcoat paint and ceramic-red caliper values were retuned for
  controlled highlights. All 14 IDs, order, lookup/fallback behavior and
  central palette usage across presets are unchanged.
- **Lighting/environment:** adds a split-sum environment BRDF (`envBRDF`)
  with a softer roughness-aware specular occlusion; the analytical
  sky/ground reflection dome is partly desaturated (less uniform blue cast),
  with a warm ground bounce, horizon band and softened sun lobe. Key sun
  radiance was reduced from `(5.4,5.0,4.4)` to `(4.8,4.45,3.95)`, a slightly
  stronger cool fill keeps castings/engine readable from orbit/chase, and a
  subtle warm low rim separates frame/engine silhouettes. Ambient hemisphere
  irradiance weight rose `0.46 -> 0.50`; clearcoat uses the same key radiance
  and a slightly lower environment weight (`0.8 -> 0.72`). Sky/fog colors and
  procedural sky structure are unchanged.
- **Shadows/contact:** near cascade half-extent tightened from `+/-5.0 m` to
  `+/-3.8 m` (depth `18..34 m`), giving ~26% finer shadow texels on the same
  map; near PCF is a per-pixel rotated Vogel disk with Gaussian weights
  (25 taps high/ultra, 9 low/medium) and slightly tighter bias. The shared
  ground shadow ellipse core alpha was eased (`0.46 -> 0.36`) and four soft
  tire-contact patches (core `0.30`, fading to zero) ground each wheel.
- **Post/tone mapping:** ACES exposure `0.84 -> 0.88`, saturation slightly
  eased (`1.02/1.04/1.05/1.07` for low/medium/high/ultra), bloom threshold
  raised to reduce haze around metal highlights (`1.00/1.02/0.98/0.94`) with
  slightly lower strength (`0.14/0.20/0.23` medium/high/ultra), SSAO radius
  reduced and strength raised (`0.40/0.38/0.36` radius,
  `0.68/0.82/0.88` strength, bias `0.022 -> 0.014`), sharpen/vignette
  `0.00/0.10/0.12/0.15` and `0.00/0.08/0.12/0.14`. Direct-output fallback
  filmic exposure was aligned to `0.88`; quality fields, fallbacks and logs
  are unchanged.
- **Composition:** orbit default distance tightened `5.8 -> 5.30 m`; chase
  camera moved closer/lower (`(-5.4,0,1.85)` -> `(-4.6,0,1.62)`, look target
  `(0.45,0,0.26)`, fov `0.95`) so the whole vehicle, wheels and driveline
  fill more of the scene region. Front and engine hero camera definitions,
  all camera modes, controls, smoothing, projection HUD offset and HUD layout
  are unchanged.

### Validation and measurements

- **CPU build/tests:**
  `./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release`
  passed **4/4** (`validation` 199.98 s, `vehicle_physics` 1.39 s,
  `visual_model` 6.34 s, `engine_operations` 7.08 s; total 214.81 s).
- **Zero-load parity:** `build/release/kinetra_cli.exe --config configs/v8.json
  --scenario start --seconds 2.4 --threads 4 --trace captures/phase5-zero-load.csv`
  produced `3,963,205` bytes, SHA-256
  `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`
  (unchanged).
- **Five-preset engine captures** (3 s, 10 threads, autopilot, engine camera,
  `--hide-dyno --hide-gauges`) in ignored `captures/phase5-polish/` all pass
  `python scripts/validate_vehicle_geometry.py captures/phase5-polish`:
  V8 `60.23 FPS`/physics `0.9968x`; V8 single-intake `59.85`/`0.9993x`;
  boxer6 `60.36`/`1.000x`; inline4 `60.35`/`1.000x`; inline6
  `60.36`/`0.9997x`; all zero audio starvation/drains and empty errors.
  Header metrics and LOD/geometry counts are exact Phase 0-4 values:
  gaps/bends `9.00/53.35`, `9.00/53.35`, `4.35/55.21`, `11.53/46.34`,
  `11.43/46.08 mm` (`8/2, 8/2, 6/2, 4/1, 6/2` primaries/collectors);
  parts `471/468/441/390/441`, materials `14`, static vertices
  `557964/550884/496908/408732/489324`, wheel `30468`, tire `23184`,
  caliper `4488`. V8 AWD LOD static remains `557964/283224/184854`, dynamic
  `149556/83580/62940`; wheel `30468/17934/11904`, caliper
  `4488/2640/2004`.
- **V8 views** (4 s, 10 threads) in ignored `captures/phase5-polish-views/`:
  front `60.19 FPS`/`0.9968x`, orbit `60.04`/`0.9980x`, chase
  `60.16`/`0.9933x`, engine `60.25`/`0.9975x`; all `visual_lod=full`, zero
  starvation/drains, empty errors. A medium-quality orbit capture
  (`--quality medium`) logged `visual_lod=reduced`,
  `visual_static_vertices=283224`, wheel `17934`, caliper `2640`, render size
  `1793x1086`, `60.35 FPS`/`1.000x`, zero starvation. All four views plus
  the five engine views were visually inspected for material contrast,
  contact grounding, shadow fit, HUD readability and artifacts.
- **Measured image check:** on the V8 engine-camera scene crop, near-white
  clipped pixels (`max RGB >= 250`) fell from `0.35%` (Phase 4) to `0.12%`
  while mean saturation eased `0.29 -> 0.23`; no crushed-black increase
  (`black 0.10% -> 0.11%`). Cast iron pan/crankcase, satin frame, stainless
  headers and cloth-like wrap are visibly distinct in engine/orbit/front
  views; no wheel or exhaust geometry moved.

### Reproduce

    ./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release
    build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase5-zero-load.csv
    Get-FileHash captures/phase5-zero-load.csv -Algorithm SHA256
    $dir = (New-Item -ItemType Directory -Force captures/phase5-polish).FullName
    $exe = (Resolve-Path 'build/release/kinetra_drive.exe').Path
    foreach ($preset in @('v8','v8-single-intake','boxer6','inline4','inline6')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera engine --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $dir "$preset.bmp"),(Join-Path $dir "$preset.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $preset" }
    }
    python scripts/validate_vehicle_geometry.py captures/phase5-polish

For the V8 views, repeat the capture loop over `front`, `orbit`, `chase`
and `engine` at 4 s into `captures/phase5-polish-views/`, plus a medium orbit
capture with `--quality medium`.

### Caveats

The environment is still an analytical procedural sky/ground dome plus sun
lobe, not an HDRI, ray-traced reflection or reflection probe; SSAO remains
half-resolution screen-space occlusion with a depth-aware blur; shadows remain
two car-following cascades. The tighter near cascade (+/-3.8 m) covers the
vehicle, wheels, driveline and local track/wall geometry with margin, but
unseen custom vehicle extensions beyond ~3.8 m from the car center would fall
outside it. Palette/material changes alter deterministic vertex color/roughness/
metal/clearcoat fields only, not geometry, part IDs or header metrics. Some
capture runs on the shared host showed transient scheduling contention
(reduced FPS/physics or starved audio); the clean sequential reruns reported
above passed all gates and were the ones inspected.

## Phase 6 final verification, capture matrix and combined CUDA release (2026-12-19)

Phase 6 is verification-only plus the final combined release install: no
renderer, physics, tire, track, engine/ECU, audio, config or preset source was
changed. The visual model overhaul (Phases 0-5) is complete. The installed CUDA
release (`out/kinetra_drive.exe`, arch 86) includes Agent 18 assist toggles,
Agent 19 physics fixes and visual Phases 0-5. Only
`scripts/validate_vehicle_views.py` and documentation were updated in the
working tree; the updated tracked `out/kinetra_drive.exe` is committed.

### Final model counts and LOD

- Parts (AWD): V8/V8-single-intake/boxer6/inline4/inline6 =
  `471/468/441/390/441`; materials `14` for all presets. V8 layouts:
  AWD/RWD/FWD = `471/443/450` parts and `557964/536340/548700` full-LOD static
  vertices respectively.
- Full-LOD static vertices (opaque+transparent):
  `557964/550884/496908/408732/489324`. Static LOD full/reduced/minimal:
  V8 `557964/283224/184854`; V8 single `550884/279948/183042`;
  boxer6 `496908/248340/160830`; inline4 `408732/198480/126576`;
  inline6 `489324/243756/157446`.
- Shared wheel vertices full/reduced/minimal = `30468/17934/11904`; tire
  `23184/23184/23184`; caliper `4488/2640/2004`. Dynamic V8 AWD LOD =
  `149556/83580/62940`.
- Exact engine-camera header metrics (primaries/collectors, surface gap,
  minimum bend radius): V8 and V8 single-intake `8/2`, `9.00 mm`, `53.35 mm`;
  boxer6 `6/2`, `4.35 mm`, `55.21 mm`; inline4 `4/1`, `11.53 mm`,
  `46.34 mm`; inline6 `6/2`, `11.43 mm`, `46.08 mm`.

### Capture matrix and final results

All captures used the installed `out/kinetra_drive.exe`, 3 s autopilot at
10 threads, `--hide-dyno --hide-gauges`, default `--quality high`, and
1434x869 client resolution. All 30 final logs have empty `error=`,
`post_fallback=0`, `audio_underrun_blocks=0`, `audio_device_queue_drains=0`,
and renderer `NVIDIA GeForce RTX 3060 Ti/PCIe/SSE2 | OpenGL 4.6.0 NVIDIA 616.56`.

Matrix cells are `FPS / physics_factor x / starved blocks` (`visual_lod=full`,
all 20 captures):

| Preset | Chase | Front | Orbit | Engine |
| --- | --- | --- | --- | --- |
| V8 | 59.84 / 0.99981 / 0 | 60.31 / 1.00000 / 0 | 60.32 / 0.99967 / 0 | 60.37 / 0.98535 / 0 |
| V8 single-intake | 60.35 / 0.99990 / 0 | 60.36 / 1.00000 / 0 | 60.26 / 1.00000 / 0 | 60.38 / 1.00000 / 0 |
| Boxer6 | 60.34 / 0.99999 / 0 | 60.35 / 0.99999 / 0 | 60.35 / 1.00000 / 0 | 60.34 / 1.00000 / 0 |
| Inline4 | 60.35 / 1.00000 / 0 | 60.35 / 1.00000 / 0 | 60.33 / 1.00000 / 0 | 60.35 / 1.00000 / 0 |
| Inline6 | 60.34 / 0.99980 / 0 | 60.36 / 0.99950 / 0 | 60.34 / 0.99984 / 0 | 60.36 / 1.00000 / 0 |

The first `v8-single-intake-engine` matrix run logged `53.78 FPS` and physics
`0.9766x` under transient shared-host contention (zero starvation); its
artifacts were discarded and the isolated sequential rerun above passed at
`60.38 FPS`, `1.00000x`, zero starvation.

Engine-camera geometry captures (`captures/phase6-final/engine/`) all pass
`python scripts/validate_vehicle_geometry.py captures/phase6-final/engine`:

| Preset | Primaries/collectors | Gap mm | Bend mm | FPS | Physics | Starved | Parts / materials / static vertices |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| V8 | 8/2 | 9.00 | 53.35 | 60.15 | 0.99857 | 0 | 471 / 14 / 557964 |
| V8 single-intake | 8/2 | 9.00 | 53.35 | 59.67 | 0.98365 | 0 | 468 / 14 / 550884 |
| Boxer6 | 6/2 | 4.35 | 55.21 | 60.31 | 0.99989 | 0 | 441 / 14 / 496908 |
| Inline4 | 4/1 | 11.53 | 46.34 | 60.30 | 1.00000 | 0 | 390 / 14 / 408732 |
| Inline6 | 6/2 | 11.43 | 46.08 | 59.91 | 0.99943 | 0 | 441 / 14 / 489324 |

V8 layout orbit captures (`--preset configs/r8-oval.json --driveline ...`):

| Layout | Parts | Static vertices | FPS | Physics | Starved | LOD |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| AWD | 471 | 557964 | 58.82 | 1.00000 | 0 | full |
| RWD | 443 | 536340 | 60.37 | 0.99322 | 0 | full |
| FWD | 450 | 548700 | 60.32 | 0.99976 | 0 | full |

V8 orbit quality/LOD checks:

| Quality | visual_lod | Parts / materials | Static / wheel / tire / caliper vertices | Render size | FPS | Physics | Starved |
| --- | --- | --- | --- | --- | ---: | ---: | ---: |
| medium | reduced | 471 / 14 | 283224 / 17934 / 23184 / 2640 | 1793x1086 | 60.36 | 1.00000 | 0 |
| low | minimal | 471 / 14 | 184854 / 11904 / 23184 / 2004 | 1434x869 | 60.33 | 1.00000 | 0 |

Visual inspection of the matrix and layout/quality contact sheets plus
full-resolution V8 engine/orbit/front/chase, Boxer6/Inline4/Inline6 engine,
and RWD/FWD orbit captures confirmed the engine bay (castings, intake,
headers, collectors, wheels/brakes) and HUD selectors/sidebar/minimap remain
readable with no obvious geometry, material, shadow or layout regressions.

### Validator extension

`scripts/validate_vehicle_views.py` now auto-detects the legacy flat seven-view
set or the Phase 6 capture layout (root with `matrix/`, `engine/`, `layouts/`
and `quality/` subdirectories, or a directory containing the
`<preset>-<camera>` matrix files). For the 5x4 matrix it requires all 20
BMP/TXT pairs, valid 1434x869 BMP headers, matching `engine_preset` and
`camera`, empty `error=`, `fps >= 55`, `physics_factor >= 0.97`,
`audio_underrun_blocks == 0`, `visual_lod=full`, materials `14`, exact
preset part/static/wheel/tire/caliper counts, exact primary/collector counts
and header gap/bend within 1 micrometer, plus wheel pose tolerances. It also
validates the five engine captures, the AWD/RWD/FWD layout orbit captures
(correct `driveline_layout`, parts and static-vertex counts) and medium/low
quality captures (correct `visual_lod`, quality, render sizes and LOD vertex
counts). Both
`python scripts/validate_vehicle_views.py captures/phase6-final` and
`python scripts/validate_vehicle_views.py captures/phase6-final/matrix`
reported `all checks passed` (exit 0).

### Tests, parity and release binary

- **CPU build/tests:**
  `./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release`
  passed **4/4** (`validation` 201.11 s, `vehicle_physics` 1.39 s,
  `visual_model` 6.54 s, `engine_operations` 7.22 s; total 216.28 s).
- **CUDA build/tests/install:**
  `./scripts/build.ps1 -Cuda -Test -Install -ToolchainRoot '../Fluid Sim 3D/.tools'`
  built arch 86 and passed **6/6** CTest cases (`validation` 201.12 s,
  `vehicle_physics` 1.43 s, `visual_model` 6.57 s, `engine_operations` 7.08 s,
  `cuda_parity` 0.22 s, `cuda_engine_conservation` 10.49 s; total 226.95 s;
  script wall time including build/install 335.92 s). The build log contains
  two pre-existing C4456 shadowing warnings in `vehicle_visual_model.cpp`
  (lines 579/582); no errors.
- **Zero-load parity:** installed
  `out/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase6-zero-load.csv`
  produced exactly `3,963,205` bytes, SHA-256
  `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`.
- **Installed release binary:** tracked `out/kinetra_drive.exe`,
  `3,131,392` bytes, SHA-256
  `0741BFAEC2328E5F1DFB0EA018DA90B39257BB097321AB632A5141A7677CC872`
  (identical to `build/cuda/kinetra_drive.exe`). Installed
  `out/kinetra_cli.exe` is ignored/untracked as before (`2,574,336` bytes,
  SHA-256 `CDAEBBD57BA36BE161A669C68FE672EEAADC11E6C1877B4E5817B2BAFAE81F0D`).
- Integrated desktop captures use the installed binary above and start
  cleanly with empty `error=` and the expected build/quality/layout log fields.

### Reproduce

    ./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release
    ./scripts/build.ps1 -Cuda -Test -Install -ToolchainRoot '../Fluid Sim 3D/.tools'
    ./out/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase6-zero-load.csv
    Get-FileHash captures/phase6-zero-load.csv -Algorithm SHA256
    $exe = (Resolve-Path 'out/kinetra_drive.exe').Path
    $matrix = (New-Item -ItemType Directory -Force captures/phase6-final/matrix).FullName
    foreach ($preset in @('v8','v8-single-intake','boxer6','inline4','inline6')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        foreach ($camera in @('chase','front','orbit','engine')) {
            $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera {3} --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $matrix "$preset-$camera.bmp"),(Join-Path $matrix "$preset-$camera.txt"),$camera
            $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
            if ($proc.ExitCode) { throw "Capture failed: $preset-$camera" }
        }
    }
    $engine = (New-Item -ItemType Directory -Force captures/phase6-final/engine).FullName
    foreach ($preset in @('v8','v8-single-intake','boxer6','inline4','inline6')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera engine --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $engine "$preset.bmp"),(Join-Path $engine "$preset.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: engine-$preset" }
    }
    $cfg = (Resolve-Path 'configs/v8.json').Path
    $preset = (Resolve-Path 'configs/r8-oval.json').Path
    $layouts = (New-Item -ItemType Directory -Force captures/phase6-final/layouts).FullName
    foreach ($layout in @('awd','rwd','fwd')) {
        $argLine = '--config "{0}" --preset "{1}" --driveline {2} --autopilot --seconds 3 --threads 10 --camera orbit --hide-dyno --hide-gauges --capture "{3}" --log "{4}"' -f $cfg,$preset,$layout,(Join-Path $layouts "v8-$layout-orbit.bmp"),(Join-Path $layouts "v8-$layout-orbit.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: layout-$layout" }
    }
    $quality = (New-Item -ItemType Directory -Force captures/phase6-final/quality).FullName
    foreach ($q in @('medium','low')) {
        $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera orbit --quality {1} --hide-dyno --hide-gauges --capture "{2}" --log "{3}"' -f $cfg,$q,(Join-Path $quality "v8-orbit-$q.bmp"),(Join-Path $quality "v8-orbit-$q.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: quality-$q" }
    }
    python scripts/validate_vehicle_geometry.py captures/phase6-final/engine
    python scripts/validate_vehicle_views.py captures/phase6-final

### Caveats

The capture matrix is single-run sequential evidence; one initial
`v8-single-intake-engine` capture was discarded for transient host contention
and rerun cleanly as noted above. `validate_vehicle_views.py` checks capture
logs/BMP headers and LOD/count fields; physics and numerical behavior remain
covered by the CTest suites (`validation`, `vehicle_physics`, `visual_model`,
`engine_operations`, `cuda_parity`, `cuda_engine_conservation`). Geometry
remains deterministic reduced-order schematic packaging with no factory CAD or
global solid-intersection solver, and the release binary is the arch-86 CUDA
build measured on this RTX 3060 Ti/OpenGL 4.6 host. Ignored capture artifacts
(`captures/phase6-final/`, `captures/phase6-zero-load.csv`, and the discarded
first engine run) are not committed; only the tracked `out/kinetra_drive.exe`
is updated in git, while `out/kinetra_cli.exe` remains ignored.


## Structural frame/chassis node-graph rebuild (Phase 7A, 2026-12-19)

Phase 7A replaces the Phase 3 stacked rectangular-stick cradle/bumper geometry with
a renderer-independent structural frame built from an explicit node/member graph.
The change is visual-only in `include/kinetra/vehicle_visual_model.hpp`,
`src/vehicle_visual_model.cpp`, `tests/visual_model.cpp` and
`scripts/validate_vehicle_views.py`; no physics, tire, track, engine/ECU, audio,
config, renderer-upload or preset source changed, no external assets/textures
were added, and no track/engine behavior or `out/` binary was modified.

### Node/member design

- **Query contract:** `kinetra::vehicleFrameSpec(cfg, info)` returns
  `VehicleFrameSpec` with declared `VehicleFrameNode` positions/joint flags,
  `VehicleFrameMember` records (unique id, `partId`, `nodeA/nodeB`, exact
  endpoint copies, role, cross-section shape/width/height/bevel, palette
  material) and approximate `VehicleFrameClearanceZone` boxes/capsules for
  wheels, header primaries, collectors/ears, exhaust tails/resonators/mufflers/
  tips, intake plenum/throttle/hoses/airboxes and coilover/arm sweeps. Nodes and
  members are chassis-local SI metres derived from `cgToFront`, `cgToRear`,
  `trackWidth`, tire radius, CG height, the suspension pickup coordinates, the
  steering/column anchors, engine cylinder stations and transaxle stations.
- **Structure:** closed cabin sills (two segments each), tunnel rails and three
  transverse floor cross-members (left/center/right segments meeting declared
  tunnel/sill nodes), open A/C pillars, roof rails and front/rear roof headers,
  dash cross-member, firewall header, front/rear bay posts and cowl crosses;
  front/rear extruded longitudinal rails, upper bay rails, vertical tower posts
  and tube tower legs/top bridges forming shock-tower portals around the actual
  coilover top mounts; front/rear crash boxes with bolted service collars and
  chamfered capped bumper beams with tow hooks; front cooling/crash support
  cross-members carrying the three heat exchangers; engine-mount arm brackets
  connecting the rear upper bay rail station to the engine-mount rubber nodes.
  Opposed-engine (boxer6) layouts route the engine-mount arm over the top of
  the low boxer exhaust via `engine_mount_bracket_top/inboard/drop` nodes
  (78 nodes / 109 members vs 72/103 for V8, V8-single, inline4 and inline6).
- **Joint rules:** every structural member starts/ends at declared nodes;
  serviceable crash-box/rail splits have cast bolted sleeves with LOD-scaled
  bolt rows; structural intersections use automatic triangular cast gusset
  plates between non-collinear incident members; suspension pickup nodes have
  cast sleeves, outboard clevis ears and pivot pins/bolts; shock-tower crowns
  have cast cap plates, boss rings and 4-bolt circles around the coilover top
  mounts; strut braces use tube sections with weld collars and central
  adjuster rings; exposed bumper-beam ends get chamfered cast end caps and
  bolts; extruded sills carry flange seams, outer seam ribs, brackets, LOD
  bolt rows and jacking pads. Cross-sections vary by role (sills 120x150 mm,
  main rails 75x95 mm front / 38x85 mm rear for collector-ear clearance,
  upper rails 50x32 mm, cross-members 45-62 x 45-70 mm, crash boxes 78x84 mm
  with crumple bands, diagonal braces/tower legs 40-42 mm tubes) rather than
  identical rectangular sticks. The rear low transverse cross-member is
  intentionally omitted because the low boxer exhaust runs through that
  corridor; the transaxle isolators are casing lugs/bobbins at the existing
  mount stations (the front/rear rails are tied by the cowl, firewall and rear
  crash bumper beam).
- **Visibility/packaging:** the cabin remains open (no side panels), the
  engine bay/headers/intake/driveline/suspension/wheels remain exposed, and
  HUD/menu/minimap layout is unchanged. Upper bay rails stop at the tower
  pickup stations instead of crossing the coilover axis; the rear-cradle
  bumper beam sits below the mufflers; steering rack/column, brake hard lines,
  ARB bushing clamps, radiators/hoses and tow hardware are retained and tied
  to the new nodes or transaxle/casing mounts.

### Part descriptors and counts

All existing public part IDs remain valid; updated pivots/materials were
applied to `frame_strut_brace_front/rear`, `frame_cross_brace_front/rear`,
`frame_tow_point_front/rear`, `floor_crossmember_front/rear`,
`frame_floor_tunnel`, `floor_underbody_left/right` and
`transaxle_lower_brace`. New stable descriptor IDs (44):
per-side `frame_tunnel_<s>`, `frame_a_pillar_<s>`, `frame_c_pillar_<s>`,
`frame_roof_rail_<s>`, `frame_front_sill_transition_<s>`,
`frame_front_bay_post_<s>`, `frame_rear_sill_transition_<s>`,
`frame_rear_bay_post_<s>`, `frame_front_rail_<s>`,
`frame_front_upper_rail_<s>`, `frame_front_crash_box_<s>`,
`frame_rear_rail_<s>`, `frame_rear_upper_rail_<s>`,
`frame_rear_engine_post_<s>`, `frame_engine_mount_arm_<s>`,
`frame_rear_crash_box_<s>` (`<s>` = `left/right`), plus
`frame_front_bumper_beam`, `frame_rear_bumper_beam`, `frame_front_cowl_cross`,
`frame_rear_cowl_cross`, `frame_front_rack_cross`,
`frame_front_cooling_cross`, `frame_front_crash_cross`,
`frame_roof_header_front`, `frame_roof_header_rear`,
`frame_dash_crossmember`, `frame_firewall_header` and `floor_crossmember_mid`.
All descriptors have unique IDs, resolved parents, palette materials, finite
pivots/axes and static flags; existing per-corner `frame_damper_tower_<c>`
IDs cover the new tower portals.

Counts (AWD): parts V8/V8-single/boxer6/inline4/inline6 =
**515/512/485/434/485**, materials **14**; V8 AWD/RWD/FWD parts
**515/487/494**. Full-LOD static vertices (opaque+transparent):
**545256/538176/488112/396024/476616**; V8 AWD/RWD/FWD static
**545256/523632/535992**. Static LOD full/reduced/minimal: V8
`545256/282732/186114`; V8 single `538176/279456/184302`; boxer6
`488112/249456/162834`; inline4 `396024/197988/127836`; inline6
`476616/243264/158706`. Shared wheel `30468/17934/11904`, tire `23184`,
caliper `4488/2640/2004`; dynamic V8 AWD LOD `149556/83580/62940`.

### Validation, clearances and captures

- **CTest `visual_model`:** in addition to all Phase 0-6 checks (exact header
  metrics `9.00/53.35`, `9.00/53.35`, `4.35/55.21`, `11.53/46.34`,
  `11.43/46.08 mm`; strict wheel/tire/caliper/dynamic LOD; layout
  AWD/RWD/FWD part/static-vertex ordering; deterministic vertex bytes; wheel
  pose errors `< 1e-5 m` / `< 0.001 rad`, actual `1.49e-8 m` and `0`), it now
  calls `vehicleFrameSpec` for every preset/layout and checks: unique finite
  node/member IDs; every member's endpoints coincide with its declared nodes
  and every member's `partId` resolves to a descriptor; no member passes
  through an unrelated node; no duplicate collinear overlapping members (only
  contiguous zero-overlap splits); positive finite cross-sections/bevels and
  palette materials; single connected component reachable from the root
  `sill_mid_left` node with no isolated nodes; and directional box/sweep
  clearance against wheel/header/exhaust/intake/suspension zones with measured
  minima printed. Worst measured clearances (mm, conservative capsule/box
  zones): V8/V8-single wheel `166.70`, header `8.11`, exhaust `16.99`,
  intake `13.00`, suspension `9.11`; boxer6 `166.70/14.83/2.05/24.00/9.11`;
  inline4 `166.70/114.94/16.99/13.00/9.11`; inline6
  `166.70/110.94/16.99/13.00/9.11`.
- **CPU build/tests:** `./scripts/build.ps1 -Test -ToolchainRoot
  '../Fluid Sim 3D/.tools' -BuildDirectory build/release` passed **4/4**
  (`validation` 199.47 s, `vehicle_physics` 1.42 s, `visual_model` 6.25 s,
  `engine_operations` 6.95 s; total 214.11 s).
- **Zero-load parity:** `build/release/kinetra_cli.exe --config configs/v8.json
  --scenario start --seconds 2.4 --threads 4 --trace captures/phase7a-zero-load.csv`
  produced `3,963,205` bytes, SHA-256
  `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`,
  byte-identical to `captures/phase6-zero-load.csv`.
- **Five-preset engine captures** (3 s, 10 threads, autopilot, engine camera,
  `--hide-dyno --hide-gauges`) in ignored `captures/phase7a-frame/` pass
  `python scripts/validate_vehicle_geometry.py captures/phase7a-frame`:
  V8 `60.19 FPS` / physics `0.99029x`, V8-single `60.35`/`0.99198x`,
  boxer6 `60.36`/`1.00000x`, inline4 `60.33`/`1.00000x`, inline6
  `60.36`/`1.00000x`; all zero audio starvation, empty errors, full LOD and
  exact header gaps/bends/primaries/collectors/counts above.
- **V8 views** (4 s front/orbit/chase) in ignored `captures/phase7a-frame-views/`:
  front `60.18 FPS`/physics `0.99633x`, orbit `60.25`/`0.99543x`, chase
  `60.11`/`0.99361x`; zero audio starvation/drains, empty errors,
  `visual_lod=full`, parts `515`, static `545256`, wheel-center error
  `1.39-1.42e-6 m`; inspected front/orbit/chase renders show connected rails,
  bolted crash boxes/flange collars, capped bumper beam with tow hook,
  tower portals, open cabin, sills/tunnel/floor and radiator supports with no
  stacked/open-ended beam cluster at the front-right corner.
- **Full matrix validation:** `scripts/validate_vehicle_views.py` expectations
  were updated to the Phase 7A part/static/LOD counts. Fresh 3 s 5x4 captures
  in ignored `captures/phase7a-matrix/` pass `python
  scripts/validate_vehicle_views.py captures/phase7a-matrix` (`all checks
  passed`): `57.17-60.37 FPS`, physics `0.99157-1.00000x`, zero starved,
  empty errors, exact counts/header metrics. Two initial captures
  (`v8-front` physics `0.96581x`, `v8-orbit` `53.65 FPS`) were discarded for
  transient host contention and rerun cleanly (`58.69 FPS`/`0.99707x`,
  `60.28`/`0.99984x`); `boxer6-engine` was also rerun in
  `captures/phase7a-frame/` cleanly (`57.07 -> 60.36 FPS`).

### Reproduce

    ./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release
    build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase7a-zero-load.csv
    Get-FileHash captures/phase7a-zero-load.csv -Algorithm SHA256
    $dir = (New-Item -ItemType Directory -Force captures/phase7a-frame).FullName
    $exe = (Resolve-Path 'build/release/kinetra_drive.exe').Path
    foreach ($preset in @('v8','v8-single-intake','boxer6','inline4','inline6')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera engine --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $dir "$preset.bmp"),(Join-Path $dir "$preset.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $preset" }
    }
    python scripts/validate_vehicle_geometry.py captures/phase7a-frame
    $views = (New-Item -ItemType Directory -Force captures/phase7a-frame-views).FullName
    $cfg = (Resolve-Path 'configs/v8.json').Path
    foreach ($camera in @('front','orbit','chase')) {
        $argLine = '--config "{0}" --autopilot --seconds 4 --threads 10 --camera {3} --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $views "v8-$camera.bmp"),(Join-Path $views "v8-$camera.txt"),$camera
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $camera" }
    }
    # Full 5x4 matrix into captures/phase7a-matrix (preset-camera.bmp/.txt) then:
    python scripts/validate_vehicle_views.py captures/phase7a-matrix

### Caveats

The frame is deterministic reduced-order engineering visualization with no
factory CAD or global solid-intersection solver; clearance checks cover the
exposed frame members against conservative wheel/header/collector/exhaust/
intake/coilover/arm zones, not every engine, driveline, suspension or detail
fastener. Joints are visual gusset/bolted-sleeve treatments without physical
bolt preload or occupant crash worthiness. Transaxle isolators are modeled as
casing lugs at the existing mount stations rather than a transverse rear
cross-member because the low boxer exhaust occupies that corridor; ARB static
mount hardware is front-crossmember tied and rear clamp-ring/bushing hardware
around the existing dynamic bar station. Capture timings are single-run
sequential evidence on this RTX 3060 Ti host; two transient contended captures
were rerun as noted. Ignored captures are not committed; no `out/` binary was
built, installed or modified.


## Animated steering wheel, column and rack mechanism (Phase 7B, 2026-12-19)

Phase 7B replaces the static Phase 3 steering wheel/column/rack visuals with a
renderer-independent, state-driven left-hand-drive steering mechanism. The
change is visual-only in `include/kinetra/vehicle_visual_model.hpp`,
`include/kinetra/vehicle_visual_library.hpp`,
`src/vehicle_visual_model.cpp`, `src/vehicle_visual_library.cpp`,
`tests/visual_model.cpp`, `scripts/validate_vehicle_views.py` and
documentation; no physics, tire, track, engine/ECU, audio, config, renderer or
`out/` binary changed, and no external assets/textures were added.

### Mechanism and packaging

- **Layout contract:** a shared `SteeringLayout` helper derives the rack
  housing at `x = cgToFront + 0.12 m`, `z = -0.16 m`, the pinion station at
  `y = +0.20 m`, the cabin U-joint just behind the dash cross-member at
  `(toe - 0.19, 0.34, 0.105)`, and the left-hand-drive (+Y) steering wheel hub
  at `y = 0.34 m`, `z = 0.145 m`, `x = firewall + 0.55*(toe - firewall)`
  (0.406-0.510 m depending on the preset firewall, 0.49-0.62 m ahead of the
  rear engine firewall/bulkhead and behind the front dash/cowl cross-member).
  The pinion tower, dash/cowl grommet plate and neck, cabin bearing support,
  column tube and shroud are chassis-fixed in the cached static mesh; all
  rotating/sliding steering parts are rebuilt per frame in the dynamic mesh.
- **Steering wheel assembly:** smooth 24/14/12 x 6/4/3-segment torus rim
  (175 mm radius, 16 mm tube) in carbon fibre with rubber 9/3 o'clock grip
  arcs, three neutral spokes at 3/9/6 o'clock with cast webs/bolts, trimmed
  hub with chrome centre cap/ring and LOD-scaled bolt circle, column
  quick-release boss, bronze 12 o'clock top marker for rotation readability,
  and left/right aluminium shift paddles with bronze outer edges/bolts behind
  the rim. Rim, grips, marker, spokes, hub, cap, bolts and paddles rotate
  rigidly with the wheel about the upper column axis.
- **Column, shafts and U-joints:** fixed cast upper column tube with clamp
  ring/bolt and carbon clamshell shroud with trim rings/ribs; rotating upper
  column shaft with LOD-scaled spline rings, bronze phase strip, quick-release
  flange/bolt circle and cabin universal-joint cross/trunnion/caps/yokes;
  rotating intermediate shaft with spline rings, phase strip, flanged ends,
  bolt circle and rack-end universal joint; cast cabin bearing-support bracket
  bolted to the dash cross-member top; rubber dash/cowl bulkhead pass-through
  grommet on a bolted cast four-bar plate with cast neck and bolts.
- **Rack, pinion and tie rods:** fixed cast rack housing with ribs/end
  caps/rubber mount bushings and cast brackets bolted to the front rack
  cross-member; open-window cast pinion tower exposing a rotating steel pinion
  gear (8/5/5 LOD-scaled teeth, marked bolt) and shaft; sliding steel rack bar
  (12.5 mm radius) with threaded end rods and bronze collars translating
  transversely; ribbed accordion boots (3/2/2 ridges, LOD-scaled 10/6/6 sides) with
  clamps attached to the fixed housing ends (+/-0.255 m) and moving rack-end
  rods, stretching/compressing with rack travel; inner rack-end ball joints at
  neutral `y = +/-0.36 m`, inner tie-rod boots/clamps, threaded mid-adjusters,
  lock rings and outer ball-joint boots/rings/bolts posed from the steering
  uprights. Rear toe links retain fixed chassis pickups at
  `x = -cgToRear - 0.11 m`, `y = +/-0.34 m`, `z = -0.16 m`. Shared palette
  and `VehicleVisualLod` detail/segment/count reductions apply throughout, and
  a new `addTorus` helper was added to the detail library.
- **Collision/visibility:** the wheel/column sit inside the open cabin above
  the floor/tunnel, clear of the dash cross-member (column passes above the
  cross-member top through the grommet/bracket), roof/pillars and pedal
  footwell volume. The engine remains unobstructed in the engine camera; the
  wheel, spokes, top marker, shafts and column are visible in
  front/orbit/chase/engine views.

### Kinematics

- **Inputs:** `VehicleState::steerAngle` (bicycle-equivalent front steer
  angle) is clamped to `+/-1.05 * maxSteerAngle` (invalid values become zero)
  and drives the steering wheel, column shaft, intermediate shaft, U-joints,
  pinion, `steering_rack_bar` and boot length. Per-wheel
  `wheelSteerAngle[frontLeft/frontRight]` (Ackermann + bump steer) pose the
  front uprights and outer tie-rod ball joints, so a nonzero toe/bump-steer
  angle with zero bicycle steer moves the outer joints while keeping the
  rack/wheel centred.
- **Ratio/translation:** fixed visual steering ratio **15.0** gives 3.0 rad
  (171.9 deg) of wheel rotation at 0.2 rad steer, 472.6 deg (1.31 turns) per
  lock and 945.2 deg lock-to-lock at the 0.55 rad configured `maxSteerAngle`.
  Rack travel is `steerAngle * 0.105 m/rad` (+Y for left steer, +21.0 mm at
  +0.2 rad, +57.75 mm at 0.55 rad). Positive (left) steer rotates the wheel
  anticlockwise as seen by the driver about the column axis and moves the rack
  toward +Y; opposite signs reverse all rotations/translations. Rotation uses
  continuous `sin/cos` transforms (no angular wrap discontinuity), with the
  spokes/paddles/12 o'clock marker neutral at zero steer and safe clamping at
  extreme inputs.
- **Metrics contract:** `VehicleVisualMetrics` adds `steeringWheelAngle`,
  `steeringRatio`, `rackTravel`, `steeringWheelTransform`,
  `steeringColumnTransform`, `steeringIntermediateTransform`,
  `steeringPinionTransform`, `steeringRackTransform`, `steeringInnerTieRod[2]`
  and `steeringOuterTieRod[2]`, and `steeringWheelAxis` (chassis-local rigid
  transforms/points; wheel/column transforms rotate by the same angle about
  the upper column line, pinion rotates about its local +Z shaft axis, rack
  transform is pure +Y translation).

### Part descriptors

- **Fixed (static):** `steering_rack` (redefined as the fixed rack assembly
  root), `steering_rack_housing`, `steering_rack_mounts`,
  `steering_pinion_tower`, `steering_column_tube`, `steering_column_shroud`,
  `steering_column_bearing_support`, `steering_firewall_grommet`,
  `steering_firewall_bracket`.
- **Animated (dynamic):** `steering_rack_bar`, `steering_rack_end_rod_fl/fr`,
  `steering_rack_inner_joint_fl/fr`, `steering_rack_boot_fl/fr`,
  `steering_rack_boot_clamp_fl/fr`, `steering_pinion`,
  `steering_universal_joint_rack`, `steering_intermediate_shaft`,
  `steering_universal_joint_cabin`, `steering_column_shaft`, `steering_wheel`,
  `steering_wheel_rim`, `steering_wheel_grips`,
  `steering_wheel_top_marker`, `steering_wheel_spokes`, `steering_wheel_hub`,
  `steering_wheel_center_cap`, `steering_wheel_bolts`,
  `steering_shift_paddle_left/right`; per-corner `steering_link_<c>` (front
  links parented to `steering_rack`, rear toe links to
  `frame_rear_cradle`), `steering_tie_rod_end_<c>` and
  `steering_tie_rod_adjuster_<c>`. Existing IDs remain valid; all 45
  `steering_*` descriptors (24 new) have unique IDs, resolved parents,
  palette materials, finite pivots/axes, unit axes for animated parts, and
  static flags on chassis-fixed hardware across all presets/layouts.

### Counts, validation and captures

- **Counts (AWD unless noted):** parts V8/V8-single/boxer6/inline4/inline6 =
  **539/536/509/458/509**, materials **14**; V8 AWD/RWD/FWD parts
  **539/511/518**. Full static vertices (opaque+transparent):
  **540384/533304/483240/391152/471744**; V8 AWD/RWD/FWD static
  **540384/518760/531120**. Static LOD full/reduced/minimal: V8
  `540384/280272/185394`; V8 single `533304/276996/183582`; boxer6
  `483240/246996/162114`; inline4 `391152/195528/127116`; inline6
  `471744/240804/157986`. Dynamic V8 AWD LOD **161772/92232/69288**; wheel
  `30468/17934/11904`, tire `23184`, caliper `4488/2640/2004` unchanged.
  Header metrics remain exact: `9.00/53.35`, `9.00/53.35`, `4.35/55.21`,
  `11.53/46.34`, `11.43/46.08 mm` (8/2, 8/2, 6/2, 4/1, 6/2).
- **CTest `visual_model`:** retains strict frame integrity/clearance, header
  metrics, deterministic byte-identical builders, wheel-pose tolerances
  (`<1e-5 m`, `<0.001 rad`) and strict static/wheel/caliper/dynamic LOD
  monotonicity, and adds steering descriptor ID/parent/material/axis/static
  checks plus kinematic builds at zero, +/-0.2 rad and toe-only states:
  deterministic identical transforms/bytes at +0.2 rad repeat, identity at
  zero steer, ratio/rack proportionality, signed wheel/column/pinion/
  intermediate rotations, opposite-sign reversals, inner tie-rod follow
  (`21.0 mm` at +0.2 rad, max outer joint error `1.49e-8 m`), outer-joint
  tracking of uprights including nonzero `wheelSteerAngle`, near-lock
  continuity and safe clamp at extreme steer, and neutral 12 o'clock
  marker/left-right paddle descriptor orientation across all five
  AWD presets (plus full 15 preset/layout descriptor count checks).
- **CPU build/tests:** `./scripts/build.ps1 -Test -ToolchainRoot
  '../Fluid Sim 3D/.tools' -BuildDirectory build/release` passed **4/4**
  (see `VALIDATION.md` for final timings).
- **Zero-load parity:** `build/release/kinetra_cli.exe --config
  configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace
  captures/phase7b-zero-load.csv` produced `3,963,205` bytes, SHA-256
  `782E729B5CC80B64471954735E472AAF2794317605AA9F480856790A940D372F`,
  byte-identical to the Phase 6/7A trace.
- **Five-preset engine captures:** 3 s, 10 threads, autopilot, engine camera,
  `--hide-dyno --hide-gauges` in ignored `captures/phase7b-steering/` pass
  `python scripts/validate_vehicle_geometry.py captures/phase7b-steering`
  (capture metrics reported in `VALIDATION.md`); `scripts/validate_vehicle_views.py`
  expectations were updated to the Phase 7B part/static/LOD counts.
- **V8 views:** 4 s front/orbit/chase/engine captures in ignored
  `captures/phase7b-steering-views/` retain full LOD, empty errors, zero audio
  starvation, wheel pose tolerances and steering wheel/column visibility in
  the open cabin without blocking the engine camera; inspected crops show the
  neutral 3-spoke wheel with 12 o'clock marker, carbon shroud/shaft to the
  dash grommet and rack, with no frame/floor/pedal collision.
- **Steering-maneuver captures:** 10 s autopilot orbit/engine captures in
  ignored `captures/phase7b-steering-maneuver/` (`steerAngle` 4.07/3.83 deg,
  front wheel angles 4.26/4.04 and 4.01/3.81 deg) show the wheel/rim marker
  rotated anticlockwise in the cabin (about 61 deg at 4.07 deg road steer),
  coherent column/shaft/dash pass-through, front wheels/wheel poses within
  tolerance and zero starvation; wheel-center/steer/camber errors remain
  within capture tolerances.

### Reproduce

    ./scripts/build.ps1 -Test -ToolchainRoot '../Fluid Sim 3D/.tools' -BuildDirectory build/release
    build/release/kinetra_cli.exe --config configs/v8.json --scenario start --seconds 2.4 --threads 4 --trace captures/phase7b-zero-load.csv
    Get-FileHash captures/phase7b-zero-load.csv -Algorithm SHA256
    $dir = (New-Item -ItemType Directory -Force captures/phase7b-steering).FullName
    $exe = (Resolve-Path 'build/release/kinetra_drive.exe').Path
    foreach ($preset in @('v8','v8-single-intake','boxer6','inline4','inline6')) {
        $cfg = (Resolve-Path "configs/$preset.json").Path
        $argLine = '--config "{0}" --autopilot --seconds 3 --threads 10 --camera engine --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $dir "$preset.bmp"),(Join-Path $dir "$preset.txt")
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $preset" }
    }
    python scripts/validate_vehicle_geometry.py captures/phase7b-steering
    $views = (New-Item -ItemType Directory -Force captures/phase7b-steering-views).FullName
    $cfg = (Resolve-Path 'configs/v8.json').Path
    foreach ($camera in @('front','orbit','chase','engine')) {
        $argLine = '--config "{0}" --autopilot --seconds 4 --threads 10 --camera {3} --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $views "v8-$camera.bmp"),(Join-Path $views "v8-$camera.txt"),$camera
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: $camera" }
    }
    $maneuver = (New-Item -ItemType Directory -Force captures/phase7b-steering-maneuver).FullName
    foreach ($camera in @('orbit','engine')) {
        $argLine = '--config "{0}" --autopilot --seconds 10 --threads 10 --camera {3} --hide-dyno --hide-gauges --capture "{1}" --log "{2}"' -f $cfg,(Join-Path $maneuver "v8-steer-$camera.bmp"),(Join-Path $maneuver "v8-steer-$camera.txt"),$camera
        $proc = Start-Process -FilePath $exe -ArgumentList $argLine -WindowStyle Hidden -Wait -PassThru
        if ($proc.ExitCode) { throw "Capture failed: steer-$camera" }
    }

### Caveats

The steering mechanism is deterministic reduced-order engineering
visualization with no factory CAD or global solid-intersection solver; fixed
brackets intentionally seat on frame nodes/members and the wheel/column
packaging is validated visually and by parameter layout rather than by a
global collision certificate. The rack/column kinematics are visual: the
15:1 steering ratio and 0.105 m/rad rack travel are fixed constants (not a new
steering input/physics model), universal joints rotate proportionally rather
than modelling non-constant-velocity joint phasing, and rack compliance,
column inertia, tire scrub and steering-wheel force feedback remain outside
the reduced-order model. Existing rear toe links keep their fixed chassis
pickups. Captures are single-run sequential evidence on this RTX 3060 Ti host;
ignored captures are not committed and no `out/` binary was built, installed
or modified.

## Runtime performance optimisation: dynamic LOD + reserved buffers (2026-12-19)

The animated vehicle batch is rebuilt in CPU-side vertex code every frame, while the full static vehicle mesh is cached once. Measuring the interactive V8 scene showed the per-frame dynamic rebuild as the main frame-time bottleneck (`profile_build_ms` 16-18 ms, `render_cpu_ms_avg` 20-21 ms, ~44-45 FPS on the available host, with physics/audio starvation).

Two renderer-only changes in `src/drive_desktop.cpp` remove that bottleneck without changing any simulation physics:

- Static geometry keeps the quality-selected LOD (`full` on high/ultra), while the animated batch uses a separate dynamic LOD (`minimal` on low, `reduced` on medium/high/ultra). The cached full-detail frame/engine/steering/brake hardware still supplies the hero detail; changing fasteners/tube resolution only on the moving batch is visually negligible at 60 FPS.
- Reusable `Builder` vertex capacity is reserved from the previous frame's dynamic counts, eliminating per-frame vector growth/reallocation.

The log adds `visual_dynamic_lod=`. Measured V8 full-quality interactive benchmark (8 s, 8 threads, ignored `captures/perf-check/`):

- `profile_build_ms` **~2.3 ms** (previously 16-18 ms), `render_cpu_ms_avg` **~5.0 ms** (previously 20-21 ms), `gpu_frame_ms_avg` ~6.7 ms, `fps` **59.99**, `fps_1pct_low` **52.8**, `frame_ms_p99` **18.9 ms**. A 10-thread run reached 58.97 FPS with lower 1% low (30.9), so 8 workers is the recommended desktop setting on this hybrid CPU while testing heavy scenes.

This is a presentation/performance-only change; CPU tests, geometry/part metrics and zero-load parity are unchanged.
