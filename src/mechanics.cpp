#include "kinetra/mechanics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace kinetra {

double EngineConfig::pistonArea() const { return pi * bore * bore * 0.25; }
double EngineConfig::displacement() const { return pistonArea() * stroke * static_cast<double>(banks.size()); }

double wrap(double angle, double period) {
    // Every engine call site keeps the angle within one period around zero;
    // fmod returns the argument exactly in that range, so avoid its expensive
    // general reduction while preserving bit-identical results.
    if (angle >= 0 && angle < period) return angle;
    if (angle < 0 && angle > -period) return angle + period;
    const double value = std::fmod(angle, period);
    return value < 0 ? value + period : value;
}

Slider slider(const EngineConfig& cfg, double localAngle) {
    const double radius = cfg.stroke * 0.5;
    const double sine = std::sin(localAngle);
    const double cosine = std::cos(localAngle);
    const double across = radius * sine;
    const double rodProjection = std::sqrt(cfg.rod * cfg.rod - across * across);
    const double pin = radius * cosine + rodProjection;
    const double distance = radius + cfg.rod - pin;
    const double area = cfg.pistonArea();
    return {distance, area * (cfg.stroke / (cfg.compression - 1) + distance),
            area * (across + across * radius * cosine / rodProjection),
            pin, radius * cosine, across};
}

double valveLift(const ValveTiming& valve, double localAngle) {
    const double t = wrap(localAngle - valve.open * degrees, cycle) / ((valve.close - valve.open) * degrees);
    if (t >= 1) return 0;
    const double sine = std::sin(pi * t);
    const double lift = sine*sine;
    return valve.lift*lift*(1+valve.nose*(1-lift));
}

double valveArea(const ValveTiming& valve, double lift) {
    return 2.0 * std::min(pi * valve.diameter * lift, pi * valve.diameter * valve.diameter / 4.0);
}

std::vector<CylinderGeometry> geometry(const EngineConfig& cfg) {
    const auto count = cfg.banks.size();
    std::vector<CylinderGeometry> result(count);
    std::array<int, 2> sizes{}, next{};
    for (const int bank : cfg.banks) ++sizes[bank];
    for (std::size_t i = 0; i < count; ++i) {
        const auto cylinder = static_cast<std::size_t>(cfg.firingOrder[i] - 1);
        result[cylinder].firingAngle = cycle * static_cast<double>(i) / static_cast<double>(count);
    }
    for (std::size_t i = 0; i < count; ++i) {
        auto& part = result[i];
        part.bank = cfg.banks[i];
        part.bankAngle = (part.bank == 0 ? -0.5 : 0.5) * cfg.bankAngle * degrees;
        part.phase = cfg.crankPhase[i] < 0 ? part.firingAngle : cfg.crankPhase[i] * degrees;
        if (cfg.crankPhase[i] >= 0) {
            const double turn = std::round((part.firingAngle - part.phase) / (2 * pi));
            part.phase = wrap(part.phase + turn * 2 * pi, cycle);
            part.firingAngle = part.phase;
        }
        if (cfg.bankAngle == 0) {
            // Inline engines use one continuous cylinder row even when cylinders
            // are split across two logical exhaust groups.
            part.station = cfg.cylinderSpacing * (static_cast<double>(i) - (count - 1) / 2.0);
        } else {
            part.station = cfg.cylinderSpacing * (next[part.bank]++ - (sizes[part.bank] - 1) / 2.0);
            if (sizes[0] && sizes[1]) part.station += part.bank == 0 ? -0.009 : 0.009;
        }
    }
    return result;
}

} // namespace kinetra
