#include "kinetra/gauge.hpp"

#include <algorithm>
#include <cmath>

namespace kinetra {

double kmhToMph(double kmh) {
    return kmh / kilometersPerHourPerMph;
}

double mphToKmh(double mph) {
    return mph * kilometersPerHourPerMph;
}

double gaugeFraction(double value, double fullScale) {
    if (!(fullScale > 0.0) || !std::isfinite(fullScale) || !std::isfinite(value)) return 0.0;
    return std::clamp(value / fullScale, 0.0, 1.0);
}

double gaugeAngleDeg(double value, double fullScale) {
    return gaugeSweepStartDeg + gaugeFraction(value, fullScale) * gaugeSweepDeg;
}

double speedometerFraction(double speedKmh) {
    return gaugeFraction(speedKmh, speedometerFullScaleKmh);
}

double speedometerAngleDeg(double speedKmh) {
    return gaugeAngleDeg(speedKmh, speedometerFullScaleKmh);
}

double tachometerFullScaleRpm(double limitRpm) {
    if (!(limitRpm > 0.0) || !std::isfinite(limitRpm)) return 9000.0;
    return std::ceil((limitRpm * 1.08) / 1000.0) * 1000.0;
}

double tachometerLimitFraction(double limitRpm) {
    if (!(limitRpm > 0.0) || !std::isfinite(limitRpm)) return 0.0;
    return gaugeFraction(limitRpm, tachometerFullScaleRpm(limitRpm));
}

double tachometerWarningRpm(double limitRpm) {
    if (!(limitRpm > 0.0) || !std::isfinite(limitRpm)) return 0.0;
    const double margin = std::clamp(limitRpm * 0.08, 300.0, 750.0);
    return std::max(0.0, limitRpm - margin);
}

double tachometerFraction(double rpm, double limitRpm) {
    if (!(limitRpm > 0.0) || !std::isfinite(limitRpm)) return 0.0;
    return gaugeFraction(rpm, tachometerFullScaleRpm(limitRpm));
}

double tachometerAngleDeg(double rpm, double limitRpm) {
    return gaugeSweepStartDeg + tachometerFraction(rpm, limitRpm) * gaugeSweepDeg;
}

bool tachometerWarningActive(double rpm, double limitRpm) {
    if (!(limitRpm > 0.0) || !std::isfinite(limitRpm) || !std::isfinite(rpm)) return false;
    return rpm >= tachometerWarningRpm(limitRpm);
}

const char* limiterWarningLabel(int gear, double rpm, double limitRpm) {
    if (!tachometerWarningActive(rpm, limitRpm)) return "";
    return gear > 0 ? "SHIFT UP" : "LIMITER";
}

} // namespace kinetra
