#pragma once

#include "kinetra/mechanics.hpp"
#include "kinetra/pipe.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <optional>

namespace kinetra {

class CudaNetwork;

struct Control {
    double throttle{};
    double brake{}; // N m, a passive dynamometer load.
    bool ignition{};
    bool starter{};
    bool idleGovernor{}; // drive-mode stabilized idle control; zero-load default keeps legacy parity
    std::optional<double> fixedStep;
    double drivelineTorque{}; // signed N m on the crank, positive assists rotation.
};

struct Cylinder {
    Gas gas; // The extensive mass, internal energy and fresh-air mass.
    double volume{}, fuel{}, burnFuel{}, burnProgress{}, burnScale{1};
    double intakeLift{}, exhaustLift{}, pressureTorque{};
    double chargeFresh{}, chargeResidual{}; // Masses sampled immediately before the last scheduled ignition.
    std::uint32_t randomState{};
    bool variableGas{};
    [[nodiscard]] Primitive state() const { return primitive(gas * (1 / volume), variableGas); }
    [[nodiscard]] double residualMass() const { return gas.mass - gas.fresh - fuel; }
};

struct EngineState {
    double time{}, angle{}, omega{}, indicatedTorque{}, frictionTorque{}, shaftTorque{}, brakeTorque{}, power{};
    double starterTorque{}, drivelineTorque{}; // N m applied to the crank in the last accepted step.
    double fuelUsed{}, pedal{}, throttle{}, intakePressure{}, exhaustPressure{}, exhaustTemperature{};
    double intakeCamOffset{}, exhaustCamOffset{}; // Positive offsets retard valve events in crank radians.
    double exhaustFlow[2]{}, exhaustVelocity[2]{}, intakeFlow{}, intakeVelocity{};
    // Accepted boundary flux, kg/s outward; diagnostic only.
    std::array<double, 2> exhaustMassFlow{}, exhaustOutletPressure{}, exhaustOutletDensity{},
        exhaustOutletTemperature{};
    std::array<double,2> inletFlow{}, inletVelocity{}, plenumPressure{}; // Mouth flow is positive outwards.
    // Per-cylinder exhaust runner acoustics, updated from the accepted CFD state.
    // Pressure is gauge pressure relative to atmosphere; dynamic is stagnation minus static.
    static constexpr int maxAcousticCylinders = 16;
    std::array<double, maxAcousticCylinders> exhaustRunnerPressure{}, exhaustRunnerDynamic{};
    std::array<double, maxAcousticCylinders> exhaustValveMassFlow{}, cylinderPressure{}, exhaustValveLift{};
    std::array<int, maxAcousticCylinders> cylinderBank{};
    int cylinderCount{};
    double exhaustRunnerLength{0.48}, exhaustTailLength{1.24};
    double intakeFlapClosure{};
    double mechanicalForce{}, valveSeatVelocity{};
    bool limiter{};
    // Read-only event/state observability for audio gating and diagnostics.
    // engineFlagsValid distinguishes states produced by Engine from synthetic
    // EngineState values constructed by tests or tools.
    bool engineFlagsValid{};
    bool ignitionOn{}, starterActive{}, fuelEnabled{}, running{};
    std::array<bool, maxAcousticCylinders> cylinderSpark{}, cylinderFueling{}, cylinderBurning{};
    double exhaustOutletRadius{0.031}; // m, metadata copied from the engine configuration
    [[nodiscard]] double rpm() const { return omega * 60 / (2 * pi); }
};

struct Balance {
    Gas ambient;
    double fuel{}, fuelSensible{}, combustion{}, cylinderHeat{}, cylinderWork{}, ductHeat{};
};

struct EngineProfile {
    double stableSeconds{}, cylinderSeconds{}, pipeSeconds{}, couplingSeconds{};
    double cudaUploadSeconds{}, cudaComputeSeconds{}, cudaDownloadSeconds{}, cudaSyncSeconds{}, cudaSubmitSeconds{};
    std::uint64_t steps{}, retries{}, firstOrder{}, cpuAssistedGroups{};
};

enum class PipeRole { intake, exhaust, airbox, tailpipe, resonator, crossover };

struct PipeLocation {
    PipeRole role;
    int number; // Cylinder index for runners, bank index otherwise.
};

struct ExhaustPathProbe {
    std::array<double, EngineState::maxAcousticCylinders> runnerExitMassFlow{};
    std::array<double, 2> collectorPressure{}, tailInletMassFlow{};
};

class Engine {
public:
    explicit Engine(EngineConfig cfg);
    ~Engine();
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
    // Includes the calling thread. Set before entering the simulation loop.
    // On hybrid CPUs worker and calling threads are restricted to performance cores.
    // A nonzero Windows affinityMask overrides that default (used by background
    // dyno-curve jobs so they can stay on efficiency cores).
    void setThreadCount(unsigned count, std::uintptr_t affinityMask = 0);
    void setCuda(bool enabled);
    void refreshFields();
    [[nodiscard]] bool usingCuda() const;
    [[nodiscard]] Primitive pipeProbe(int pipe,double cellFraction) const;
    // Read accepted interface fluxes (kg/s along the ducts) and tank pressure
    // (Pa). Computed only when diagnostics request them.
    [[nodiscard]] ExhaustPathProbe exhaustPathProbe() const;

private:
    struct Tank {
        Gas gas;
        double volume;
        [[nodiscard]] Primitive state(bool variable) const { return primitive(gas * (1 / volume), variable); }
    };

    template<bool variable> [[nodiscard]] bool stage(const Control& control, double dt, bool linear);
    int addPipe(PipeRole role, int number, double length, double diameter, Primitive initial);
    void commit();
    [[nodiscard]] Primitive port(int pipe,bool left) const;
    [[nodiscard]] Primitive stagedPort(int pipe,bool left) const;
    [[nodiscard]] Gas flux(int pipe,bool left) const;
    EngineConfig config_;
    std::vector<CylinderGeometry> layout_;
    std::vector<Cylinder> cylinders_, nextCylinders_;
    std::vector<Pipe> pipes_;
    std::vector<PipeLocation> locations_;
    std::vector<std::array<int, 2>> runners_;
    std::array<int, 2> tails_{-1, -1}, resonators_{-1, -1};
    std::array<int, 2> crossover_{-1,-1};
    std::array<int,2> airboxes_{};
    std::array<Tank,2> plenums_{}, nextPlenums_{};
    Tank merge_{}, nextMerge_{};
    std::array<Tank, 2> collectors_, nextCollectors_;
    EngineState state_, nextState_;
    EngineProfile profile_;
    Balance balance_, nextBalance_;
    double idleThrottleScale_{1};
    double idleIntegral_{}, nextIdleIntegral_{};
    double idleRpmFilter_{}, nextIdleRpmFilter_{};
    double idleRpmRate_{}, nextIdleRpmRate_{};
    std::array<double, EngineState::maxAcousticCylinders> stagePhase_{};
    std::array<double,4> reflection_{}, nextReflection_{};
    bool detailedProfiling_{};
    class Dispatch;
    std::unique_ptr<Dispatch> dispatch_;
#ifdef KINETRA_HAS_CUDA
    std::unique_ptr<CudaNetwork> device_;
#endif
};

// Worker count that leaves headroom for rendering and audio on an otherwise
// idle hybrid CPU. Always within Engine::setThreadCount's 1..12 range.
[[nodiscard]] unsigned defaultWorkerCount();

} // namespace kinetra
