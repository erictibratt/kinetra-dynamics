#pragma once

#include "kinetra/mechanics.hpp"
#include "kinetra/pipe.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace kinetra {

struct Control {
    double throttle{};
    double brake{}; // N m, a passive dynamometer load.
    bool ignition{};
    bool starter{};
    std::optional<double> fixedStep;
};

struct Cylinder {
    Gas gas; // The extensive mass, internal energy and fresh-air mass.
    double volume{}, fuel{}, burnFuel{}, burnProgress{}, burnScale{1};
    double intakeLift{}, exhaustLift{}, pressureTorque{};
    std::uint32_t randomState{};
    [[nodiscard]] Primitive state() const { return primitive(gas * (1 / volume)); }
    [[nodiscard]] double residualMass() const { return gas.mass - gas.fresh - fuel; }
};

struct EngineState {
    double time{}, angle{}, omega{}, indicatedTorque{}, frictionTorque{}, shaftTorque{}, brakeTorque{}, power{};
    double fuelUsed{}, throttle{}, intakePressure{}, exhaustPressure{}, exhaustTemperature{};
    double exhaustFlow[2]{}, exhaustVelocity[2]{}, intakeFlow{}, intakeVelocity{};
    double mechanicalForce{}, valveSeatVelocity{};
    bool limiter{};
    [[nodiscard]] double rpm() const { return omega * 60 / (2 * pi); }
};

struct Balance {
    Gas ambient;
    double fuel{}, fuelSensible{}, combustion{}, cylinderHeat{}, cylinderWork{}, ductHeat{};
};

struct EngineProfile {
    double stableSeconds{}, cylinderSeconds{}, pipeSeconds{}, couplingSeconds{};
    std::uint64_t steps{}, retries{}, firstOrder{};
};

enum class PipeRole { intake, exhaust, airbox, tailpipe, resonator };

struct PipeLocation {
    PipeRole role;
    int number; // Cylinder index for runners, bank index otherwise.
};

class Engine {
public:
    explicit Engine(EngineConfig cfg);
    double step(const Control& control, double maxStep = 1.0 / 30000);
    [[nodiscard]] const EngineState& state() const { return state_; }
    [[nodiscard]] const EngineConfig& config() const { return config_; }
    [[nodiscard]] const std::vector<Cylinder>& cylinders() const { return cylinders_; }
    [[nodiscard]] const std::vector<CylinderGeometry>& layout() const { return layout_; }
    [[nodiscard]] const std::vector<Pipe>& pipes() const { return pipes_; }
    [[nodiscard]] const std::vector<PipeLocation>& locations() const { return locations_; }
    [[nodiscard]] const EngineProfile& profile() const { return profile_; }
    [[nodiscard]] const Balance& balance() const { return balance_; }
    [[nodiscard]] Gas inventory() const;
    [[nodiscard]] std::size_t cellCount() const;
    void enableProfiling(bool enabled) { detailedProfiling_ = enabled; }

private:
    struct Tank {
        Gas gas;
        double volume;
        [[nodiscard]] Primitive state() const { return primitive(gas * (1 / volume)); }
    };

    [[nodiscard]] bool stage(const Control& control, double dt, bool linear);
    int addPipe(PipeRole role, int number, double length, double diameter, Primitive initial);
    void commit();
    EngineConfig config_;
    std::vector<CylinderGeometry> layout_;
    std::vector<Cylinder> cylinders_, nextCylinders_;
    std::vector<Pipe> pipes_;
    std::vector<PipeLocation> locations_;
    std::vector<std::array<int, 2>> runners_;
    std::array<int, 2> tails_{-1, -1}, resonators_{-1, -1};
    int airbox_{};
    Tank plenum_, nextPlenum_;
    std::array<Tank, 2> collectors_, nextCollectors_;
    EngineState state_, nextState_;
    EngineProfile profile_;
    Balance balance_, nextBalance_;
    double idleIntegral_{}, nextIdleIntegral_{};
    bool detailedProfiling_{};
};

} // namespace kinetra
