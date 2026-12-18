# Keyboard driving research and input ergonomics

Date: 2026-12-18. Scope: how comparable racing games/simulators make digital keyboard driving playable, and which of those input-only
principles are reasonable for Kinetra without adding new driver-assistance systems. Web pages and repository documentation below were
read only as references; no third-party code or assets were copied.

## Summary of findings

- **Digital keys need device-specific shaping, not physics changes.** A keyboard key is binary (0 or 1), while a gamepad stick/trigger
  or wheel gives a continuous axis. Racing games commonly convert keyboard key *states* into ramped virtual axes before they reach the
  same vehicle controls used by analog devices. Analog stick/wheel input usually bypasses (or uses separate) smoothing so it remains
  direct and 1:1. Examples: GT3 Revisited's keyboard bindings use `ramp=` "seconds to reach full value" (`W` 0.12 s, `S` 0.08 s,
  `A/D` 0.2 s) while gamepad/trigger inputs keep pressure; Assetto Corsa exposes keyboard-only Steering speed, Opposite lock speed and
  Return rate sliders alongside controller speed sensitivity/filter; BeamNG.drive has keyboard-specific input rates/filters separate from
  the wheel's direct filter.
- **Steering is best treated as a rate-limited virtual wheel angle.** Holding a steer key moves a steering request toward full lock at
  a finite build rate; releasing returns it toward centre at a return rate; pressing the opposite key while still steered unwinds the
  existing angle (opposite-lock) before building the other way. Assetto Corsa's keyboard sliders explicitly separate "Steering speed"
  (hold), "Opposite lock speed" (turn against a slide) and "Return rate" (centre on release), and BeamNG's developer responses point to
  separate `kbdInRate`/`kbdOutRate` values and slower/faster keyboard filters. Community tuning commonly raises opposite-lock speed to
  catch slides and lowers steering speed to avoid twitchiness; too slow a rate is described as "sloppy" or delayed.
- **Tap-to-steer works when the ramp is simple and predictable.** Keyboard drivers approximate analog modulation by tapping keys.
  With a linear ramp, a tap's peak deflection is proportional to hold duration and the release returns cleanly; short taps produce small
  corrections while held keys build to full lock. Complex tap detectors or hidden hold-timers make the response less predictable. GT3's
  documentation describes D-pad/keyboard steering as full lock turned in at a slow digital rate and let back faster, and its keyboard
  ramps are short linear time-to-full values. TrackMania's keyboard ecosystem uses explicit stepped Action Keys (20/40/60/80/100%
  clamps) and an alternative "analog keyboard" tool that gradually increases steering from 15% to 100% and decays over time, which
  illustrates the same digital-to-analog trade-off: small taps for precision, held keys for full lock.
- **Speed/yaw-dependent steering belongs in the vehicle/steering controller, not a second keyboard filter.** Games such as BeamNG,
  Assetto Corsa and Forza-style controllers apply speed sensitivity, steering curves, grip limits or yaw-rate targets to the steering
  request after input shaping. Kinetra already has a Forza-style speed-sensitive/yaw-rate-target steering controller in `DriveSession`
  (grip-limited feedforward plus PI yaw trim, Ackermann geometry, understeer-gradient compensation). Duplicating speed sensitivity in
  the keyboard filter would stack two assists and change analog-vs-keyboard parity. This pass therefore shapes only the digital key
  path and leaves all steering assistance in `DriveSession` unchanged.
- **Progressive throttle/brake from binary keys follows the same short-ramp principle.** Short rise times (typically roughly 0.08–0.3 s
  to full in the references) give a smoother launch and allow partial-throttle/brake taps without losing full-scale capability. GT3
  Revisited uses ramped keyboard pedals by default; LibreCorsa documents keyboard throttle/brake ramps ("Throttle rise", "Brake rise")
  plus configurable steering smoothing/return; the common keyboard-racing advice is that partial pedal modulation is only possible by
  ramping or tapping, and assists are often suggested when games leave keys purely binary. Releasing should return to zero cleanly and
  holding a key must reach exactly 1.0 so full throttle and emergency braking remain reliable. Brake rise is kept shorter than
  throttle rise because braking needs immediate authority, while throttle benefits more from a gentle launch ramp.
- **Launch/clutch/shift ergonomics are mostly edge handling, clear state, and obvious mis-shift rejection.** Keyboard-specific
  ergonomics should preserve edge-triggered discrete actions (one shift per key press, reverse/reset on press), keep the clutch key's
  immediate disengagement for Shift+E/Q ordering, and let the existing transmission controller own clutch engagement, shift timing,
  rev matching/blips and the limiter-aware automatic/DCT schedule. Input-layer gear selection can cheaply reject obvious over-revs
  (a downshift whose predicted engine speed in the target gear exceeds the configured limiter) and reverse engagement while moving
  forward, mirroring the transmission's own candidate rules rather than adding a stability/traction system. Progressive keyboard
  throttle also makes manual/DCT launches smoother because the clutch is fed a rising pedal demand instead of a step.
- **Keyboard cannot match analog control, and that gap should not be hidden with new assists.** Reviews and guides repeatedly note
  that digital keys lack partial steering/throttle/brake resolution and that analog sticks/triggers/wheels are more precise. That is
  acceptable: this pass keeps the existing TC/ABS/ESC/steering-assist/auto-hold behavior exactly as-is, does not add levels or
  automatic countermeasures, and documents keyboard shaping as an input-ergonomics layer only.

## Sources reviewed

| Source | Relevant takeaway |
| --- | --- |
| [GT3 Revisited input documentation](https://github.com/matt-pulsipher/GT3-revisited/blob/master/docs/INPUT.md) | Keyboard `ramp=` values are seconds to full value (`W` 0.12, `S` 0.08, `A/D` 0.2); keyboard axes are ramped while gamepad/trigger pressure stays analog; D-pad/keyboard steering turns in at a slow digital rate and returns faster. |
| [Assetto Corsa keyboard controls guide (SOLOX)](https://solox.gg/assetto-corsa-keyboard-controls) | Keyboard screen separates Steering speed (hold), Opposite lock speed (steer against a slide) and Return rate (centre on release); keys are on/off so the game turns the virtual wheel at a set speed. |
| [Assetto Corsa keyboard settings discussion (Steam)](https://steamcommunity.com/app/244210/discussions/0/350542050094261908) | Community settings show independent steering speed, opposite-lock speed and return rate; players trade crispness against overshoot. |
| [Assetto Corsa controller settings guide (CM Hub)](https://www.content-manager.org/assetto-corsa-controller) | Steering speed/gamma/filter are controller settings; too high a steering speed is twitchy, too low/slow is sluggish; filter smooths rapid corrections. |
| [BeamNG.drive forum: adjusting keyboard steering rate](https://beamng.com/threads/adjusting-steering-rate-for-keyboard-user.32772) | BeamNG developer points to keyboard input rates `kbdInRate`/`kbdOutRate` and slower/faster filters; wheel uses a direct filter; users note smoothing makes small corrections stable but too much delays drift/oversteer corrections. |
| [BeamNG steering assist script snippet](https://gist.github.com/ikt32/207027cc29f1869a43f6ccef054e3845) | Shows keyboard steering rates (`kbdInRate = 2.2`, `kbdOutRate = 1.6`) and steering-speed scaling by steering lock/understeer; illustrates asymmetric in/out keyboard rates. |
| [BeamNG Advanced Steering mod](https://github.com/adam10603/BeamNG-Advanced-Steering) | Distinguishes keyboard/controller filters from wheel-direct; a smooth keyboard filter lowers steering speed/authority compared with a fast keyboard filter. |
| [BeamNG v0.25 release notes](https://www.beamng.com/game/news/patch/beamng-drive-v0-25/) | Patch notes mention gamepad/keyboard countersteer help and improved force-feedback response latency, showing steering-assist features and keyboard input shaping are handled as separate layers. |
| [TrackMania keyboard tips / Action Keys](https://www.trackmania.com/clubs/330/news/631823?lang=en) | Digital-device tips describe Action Keys as 20/40/60/80/100% steering clamps to approximate analog steering; keyboard still relies on taps and toggles. |
| [TrackMania analog-key alternative](https://github.com/Kh4n/TrackmaniaAKAlternative) | Gradually increases steering from 15% to 100% at a fixed rate and decays over time, then holds as long as activated; illustrates tap/hold digital-steering ramps. |
| [LibreCorsa controls documentation](https://docs.librecorsa.org/playing/controls) | Keyboard throttle/brake inputs ramp smoothly like pedals with configurable throttle rise, brake rise, steering smoothing and steering return. |
| [GameDev.net: how to handle keyboard input in racing games](https://www.gamedev.net/forums/topic/648471-how-to-handle-keyboard-input-in-racing-games) | Suggests interpreting steer keys as angular velocity of a virtual wheel with centring/restitution, then evaluating whether speed dependence is needed. |
| [Game Development Stack Exchange: oversteering with digital input](https://gamedev.stackexchange.com/questions/44884/prevent-oversteering-catastrophe-in-racing-games) | Notes keyboard/touchscreen digital input lacks modulation and that varying steering response with speed is a common mitigation. |
| [RaceRoom keyboard controls guide (SOLOX)](https://solox.gg/raceroom-keyboard-shortcuts) | Keyboard guide relies on taps and recommends existing driving aids because keys are 0%/100%; useful contrast for why we do not add new assists here. |
| [iRacing keyboard shortcuts](https://www.iracing.com/keyboard-shortcuts) | Wheel-first sim where keyboard is mainly menu/shortcut control; controls are not a keyboard-driving ergonomics reference. |

## Implemented input-only design (Agent 7)

Renderer-independent pure helpers live in `include/kinetra/keyboard_input.hpp` and `src/keyboard_input.cpp` (`kinetra_core`). The
desktop app feeds raw key booleans into `KeyboardInputFilter::update(raw, dt)` once per frame in physical time and combines the filtered
keyboard values with the direct analog gamepad path (`max` for pedals, additive/clamped for steering, unchanged). No physics, engine,
ECU, tire, drivetrain, track, audio, config, dyno, autopilot or rendering code was changed; `src/drive_graphics_post.hpp` is untouched.

### Defaults and constants (`KeyboardInputConfig`)

| Setting | Default | Meaning |
| --- | ---: | --- |
| `steeringBuildTime` | `0.16 s` | Hold a steer key from centre to full request (was 0.14 s linear ramp). |
| `steeringReturnTime` | `0.11 s` | Release both steer keys from full request to centre (was 0.09 s). |
| `steeringOppositeLockTime` | `0.07 s` | Full-scale rate while a steer input is unwinding an existing opposite request toward centre; after crossing zero the normal build rate applies. Applying the opposite key from full left reaches centre in 0.07 s (previously 0.14 s) and full right in 0.23 s (previously 0.28 s). |
| `throttleRiseTime` | `0.25 s` | Hold W/Up from 0 to exactly 1.0, then hold 1.0 (previously a binary step to 1.0). |
| `throttleFallTime` | `0.16 s` | Release W/Up from 1.0 to 0. |
| `brakeRiseTime` | `0.12 s` | Hold S/Down from 0 to exactly 1.0, then hold 1.0 (previously a binary step to 1.0). |
| `brakeFallTime` | `0.10 s` | Release S/Down from 1.0 to 0. |

- Steering treats `A/Left` as positive (left) and `D/Right` as negative (right), preserves the existing sign convention, clamps to
  `[-1, 1]`, and treats both keys held as a neutral/return request. Frame-rate independence is enforced by integrating in physical time
  with exact splitting at the zero-crossing during reversal; desktop clamps `dt` to `[0, 0.05] s` as before. Invalid timing
  configurations are rejected by the constructor.
- Throttle and brake are independent 0..1 ramps; holding a key reaches exact 1.0 and stays there, so full-throttle launches and
  emergency/full braking remain available. Taps produce a proportional partial value; both pedals can be held together as before.
- Discrete actions remain edge-triggered: `E/Q` shift once per key-down, `R` reverse, `Backspace` reset, `Space` handbrake direct,
  Shift clutch mapping (`Shift` held deactivates/engages the pedal state before a simultaneous shift pulse is dispatched), and
  `G/H/F1/F2/F3/V/1-4/Esc`, mouse and XInput paths are preserved. No new key binding (including no F4 binding) was added.
- **Input-layer shift gate** (`evaluateKeyboardShiftGate`, pure helper): mirrors `DriveSession`'s candidate rules (gear range, R only
  near standstill <= 1.5 m/s, 1st downshift to reverse/neutral, upshift from R to 1st) and rejects an obvious over-rev downshift when
  the target forward gear's predicted engine speed `speed / tireRadius * |totalRatio(targetGear)| * 60 / (2*pi)` exceeds the active
  engine's configured limiter RPM. It returns stable reason ids (`allowed`, `over_rev`, `reverse_too_fast`, `invalid_gear`,
  `no_change`). Desktop forwards accepted digital shift pulses (keyboard `E/Q` and gamepad X/B edges) and logs requests/blocked/last
  gate; `DriveSession` remains the sole owner of shift timing, clutch requirements, rev matching/blips and the limiter-aware
  automatic/DCT schedule, which is left untouched.
- Existing analog gamepad/wheel steering and trigger inputs bypass `KeyboardInputFilter` and stay direct; the existing steering
  smoothing/assists in `DriveSession` apply identically to both paths as before.
- New desktop log fields (additive; existing key set preserved): `keyboard_steer`, `keyboard_throttle`, `keyboard_brake`,
  `keyboard_shift_requests`, `keyboard_shifts_blocked`, `keyboard_last_shift_gate`.

## Verification plan and measured before/after behavior

Targeted unit tests in `tests/validation.cpp` (`keyboardInputErgonomics`, `keyboardShiftGateTest`, `keyboardDriveIntegration`,
`keyboardManualLaunchTest`) cover config validation, exact 600 Hz timing, 60 Hz tap/reversal/slalom/lane-change-like sequences,
determinism, boundedness and per-frame rate limits, independent pedal ramps/full holds/clean releases, shift-gate cases with the
default driveline/limiter, a DCT keyboard launch/steady-left/reversal/full-braking session run and a manual clutch-release launch plus
Shift+E upshift. See `VALIDATION.md` for the recorded test metrics and desktop/headless evidence.

| Behavior | Before (linear 0.14/0.09 s + binary pedals) | After (this pass) |
| --- | ---: | ---: |
| Steering centre -> full lock | 0.14 s | 0.16 s |
| Steering full lock -> centre | 0.09 s | 0.11 s |
| Steering opposite-lock unwind full lock -> centre | 0.14 s | 0.07 s |
| Steering full left -> full right | 0.28 s | 0.23 s |
| 50 ms steering tap peak request (60 Hz, 3 frames) | 0.357 | 0.3125 |
| Throttle 0 -> 1 / 1 -> 0 | instant / instant | 0.25 s / 0.16 s |
| Brake 0 -> 1 / 1 -> 0 | instant / instant | 0.12 s / 0.10 s |
| Full throttle/brake command after hold | 1.0 immediate | 1.0 after 0.25 s / 0.12 s, then held exactly |
| Obvious over-rev downshift (predicted RPM > limiter) | forwarded; transmission ignores or shifts | rejected at input gate with `over_rev` reason; `DriveSession` untouched |
| Analog gamepad/wheel path | direct | direct, unchanged |

## Remaining limitations

- Tuning is code constants (`KeyboardInputConfig` defaults), not yet an in-game slider/options panel; no persistence or per-user profile.
- Values were chosen from published/community input shaping ranges and analyzed deterministically; no human feel study or analog-keyboard
  (hall-effect) support was performed in this pass.
- The shift gate uses the latest ~80 Hz published telemetry snapshot and conservative predicted gear RPM; trace/borderline cases still
  fall back to `DriveSession`'s own exact state checks. It intentionally does not prevent low-RPM upshifts, lugging, wheelspin or other
  driver mistakes beyond obvious over-rev/range/reverse-speed cases, and is not a driving aid.
- Keyboard steering remains digital: rapid taps approximate partial steering, but precision is below a wheel/analog stick, especially
  during slides. Existing assists and their tuning are unchanged, and no new assistance levels or automatic countermeasures were added.
