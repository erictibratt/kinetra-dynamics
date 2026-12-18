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
