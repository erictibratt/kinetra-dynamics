#pragma once

#include "kinetra/engine.hpp"
#include <algorithm>

namespace kinetra {

inline Control warmStart(const EngineState& state) {
    return {0,0,true,state.time<0.9,{}};
}

inline Control fullLoadSweep(const EngineState& state) {
    auto input=warmStart(state);
    if(state.time<1.05) return input;
    const double rpm=state.rpm();
    const double target=1500+6500*std::clamp((state.time-1.05)/5,0.0,1.0);
    input.throttle=1;
    input.brake=std::clamp(300+0.36*(rpm-target),0.0,620.0)
              * std::clamp((rpm-650)/650,0.0,1.0);
    return input;
}

// Speed-controlled absorber. The engine accelerates under its own torque.
class DynoHold {
public:
    DynoHold(double targetRpm, double pedal) : targetRpm_(targetRpm), pedal_(pedal) {}

    Control operator()(const EngineState& state) {
        auto input = warmStart(state);
        const double dt = state.time - lastTime_;
        lastTime_ = state.time;
        filteredRpm_ += dt / (0.045 + dt) * (state.rpm() - filteredRpm_);
        if (state.time < 1.05) return input;

        input.throttle = pedal_ * std::clamp((state.time - 1.05) / 0.3, 0.0, 1.0);
        const double error = filteredRpm_ - targetRpm_;
        const double proportional = 0.32 * error;
        const double proposed = proportional + integral_ + 1.15 * error * dt;
        // Freeze the integral when the correction asks for more unavailable brake torque.
        if ((proposed >= 0 || error > 0) && (proposed <= maximumBrake || error < 0))
            integral_ += 1.15 * error * dt;
        input.brake = std::clamp(proportional + integral_, 0.0, maximumBrake);
        return input;
    }

    static constexpr double maximumBrake = 650; // N m

private:
    double targetRpm_, pedal_;
    double lastTime_{}, filteredRpm_{}, integral_{};
};

} // namespace kinetra
