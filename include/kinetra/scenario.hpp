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

} // namespace kinetra
