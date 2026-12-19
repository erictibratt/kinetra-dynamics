# Agentstatus

Uppdaterad: 2026-12-19 10:58

Master: `59d1cb5` Mark steering audit done and track assist toggle agent

19 agenter: 17 klara/integrerade, 2 aktiva, 0 ovriga

| # | Agent | Uppgift | Status | Branch | Senaste commit | Worktree | Detaljer |
|---:|---|---|---|---|---|---|---|
| 1 | Idle exhaust resonance | Fix intermittent hot-gas resonance from unconfigured resonator/crossover heat transfer | Klar - integrerad | agent1/idle-audio | 9a7489a Fix intermittent idle exhaust resonance from unconfigured resonator and crossover heat transfer | idle-audio |  |
| 2 | Interactive dyno chart | Full-load torque/power chart in the 3D HUD with cache and background computation | Klar - integrerad | agent2/dyno-graph | 1d9ac95 Add interactive full-load dyno chart to 3D drive HUD | dyno-graph |  |
| 3 | Speedometer/RPM gauges | Motorsport speedometer, tachometer, shift lights and HUD toggle | Klar - integrerad | agent3/speedo-gauges | b08b46f Add motorsport speedometer and RPM gauge cluster to 3D drive HUD | speedo-gauges |  |
| 4 | Idle governor / boxer6 rev-hang | Normalize idle governor area across intakes and remove idle hunting/rev-hang | Klar - integrerad | agent4/idle-governor | 2a86e27 Fix idle governor normalization, anti-windup and rev-hang | idle-governor |  |
| 5 | Tracks, GP circuit, 3D world and map | Selectable OVAL/GP/DRAG tracks, procedural 3D world and modern HUD minimap | Klar - integrerad | agent5/track-map | e05c5bd Add selectable tracks, technical GP circuit, 3D track world and HUD map rework | track-map |  |
| 6 | High-end graphics pass | HDR post-processing, ACES, SSAO, bloom, cascaded shadows, PBR/clearcoat polish and quality presets | Klar - integrerad | agent6/graphics | ccf2c99 Add HDR post-processing, two-cascade shadows and PBR material polish to 3D drive renderer | graphics |  |
| 7 | Keyboard driving UX | Research keyboard driving in other games; input-only steering/pedal/shift ergonomics without new assistance | Klar - integrerad | agent7/driver-experience | 0c8d97b Add keyboard driving research and input-only ergonomics | driver-experience |  |
| 8 | Limiter-aware upshift schedule | Cap automatic/DCT upshifts below each engine limiter; fix inline4 never upshifting | Klar - integrerad | agent8/shift-schedule | 572db8b Relax upshift limiter margin to preserve sport shift points | shift-schedule |  |
| 9 | Sport shift calibration | Data-driven realistic automatic/DCT sport shift points and downshift behavior per engine | Klar - integrerad | agent9/sport-shift-calibration | 8cc7b1b Calibrate sport shift schedule per engine from dyno curves and shift time | sport-shift-calibration |  |
| 10 | Driveline selector AWD/RWD/FWD | Selectable AWD/RWD/FWD driveline via HUD selector/F4 and CLI --driveline | Klar - integrerad | agent10/driveline-selector | df2cb13 Add selectable AWD/RWD/FWD driveline layout selector | driveline-selector |  |
| 11 | Optimization audit | Read-only audit of performance, architecture, tests and documentation optimization opportunities | Klar - read-only | - | - | - | Report: OPTIMIZATION_AUDIT.md |
| 12 | Acoustic realism proposals | Read-only road map for physically grounded engine/exhaust/vehicle audio realism improvements | Klar - read-only | - | - | - | Report: AUDIO_REALISM_PROPOSALS.md |
| 13 | Audio realism phase 1 | Deterministic audio baseline harness and opt-in candidate paths for fixed-gain mastering, start/stop gate, path/topology, outlet radiation/directivity, flow noise and 48/96 kHz checks | Klar - integrerad | agent13/audio-realism-phase1 | bf1e170 Add opt-in audio realism phase 1 chain, regression harness and 48/96 hardening | audio-realism |  |
| 14 | Audio candidate isolation and repair | Diagnose rejected audio candidate, fix A/B export/gate/coupling defects, preserve legacy default and build legacy-anchored conservative candidate with stereo float A/B isolation matrix | Klar - integrerad | agent14/audio-candidate-isolation | cb4cbce Diagnose audio candidate, preserve legacy-anchored repair and float A/B export | audio-candidate |  |
| 15 | Audio fidelity experiments | Stage opt-in dynamics (AGC correction), 430 Hz modal trials, layer/stem diagnostics, shutdown tail and sweep/events analysis on the new standard | Klar - integrerad | agent15/audio-dynamics-detail | f5c3f15 Add staged opt-in audio fidelity experiments and diagnostics | audio-fidelity |  |
| 16 | Vehicle geometry phase 1 (Codex) | Refine connected exposed vehicle frame and engine-specific exhaust visual geometry with geometry validation script | Klar - integrerad | codex/vehicle-geometry-phase1 | 4998ab1 Refine connected vehicle frame and engine-specific exhaust geometry | vehicle-geometry-phase1 |  |
| 17 | Steering and 3D vehicle physics audit | Read-only analysis of steering, suspension/damping/roll, tire slip/peak grip, Ackermann, input system and validation gaps with prioritized improvement proposals | Klar - read-only | - | - | - |  |
| 18 | Assist toggles UI and CLI | Add live HUD selector/menu and CLI options to toggle TC/ABS/ESC/steering assist/auto-hold/idle assist while preserving defaults and existing behavior | Aktiv - vantar pa commit | agent18/assist-toggles | 8757d7c Record vehicle geometry integration verification and steering audit status | assist-toggles |  |
| 19 | Steering and vehicle physics fixes | Fix confirmed steering/vehicle/tire/track/input defects from the physics audit and implement verified reduced-order realism improvements with tests | Aktiv - vantar pa commit | agent19/physics-fixes | 59d1cb5 Mark steering audit done and track assist toggle agent | physics-fixes |  |

Genereras med `./scripts/agent_status.ps1 -WriteMarkdown`; manifestet finns i `agents-status.json`.
