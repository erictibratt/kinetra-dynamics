#pragma once

namespace kinetra {

// Presentation-only gauge helpers for the 3D drive HUD. Physics remains in SI;
// speed is converted for display only and engine speed is read in RPM from the
// live DriveTelemetry/EngineState. Angles are in screen-space degrees for the
// HUD coordinate system (x right, y down): 0 is right, 90 is down, 180 is left,
// 270 is up. The sweep starts at the lower-left and increases clockwise through
// the top to the lower-right.
inline constexpr double kilometersPerHourPerMph = 1.609344; // exact
inline constexpr double gaugeSweepStartDeg = 135.0;
inline constexpr double gaugeSweepDeg = 270.0;
inline constexpr double speedometerFullScaleKmh = 320.0;

[[nodiscard]] double kmhToMph(double kmh);
[[nodiscard]] double mphToKmh(double mph);
[[nodiscard]] double gaugeFraction(double value, double fullScale);
[[nodiscard]] double gaugeAngleDeg(double value, double fullScale);
[[nodiscard]] double speedometerFraction(double speedKmh);
[[nodiscard]] double speedometerAngleDeg(double speedKmh);

// Tachometer range uses the current engine's configured limit RPM with a
// visible redline band above the limiter rather than a hard-coded V8 scale.
[[nodiscard]] double tachometerFullScaleRpm(double limitRpm);
[[nodiscard]] double tachometerLimitFraction(double limitRpm);
[[nodiscard]] double tachometerWarningRpm(double limitRpm);
[[nodiscard]] double tachometerFraction(double rpm, double limitRpm);
[[nodiscard]] double tachometerAngleDeg(double rpm, double limitRpm);
[[nodiscard]] bool tachometerWarningActive(double rpm, double limitRpm);
// Empty when not near the configured limiter; otherwise SHIFT UP in a forward
// gear or LIMITER in neutral/reverse.
[[nodiscard]] const char* limiterWarningLabel(int gear, double rpm, double limitRpm);

} // namespace kinetra
