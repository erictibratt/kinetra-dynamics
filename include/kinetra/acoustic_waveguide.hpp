#pragma once

#include "kinetra/engine.hpp"

#include <array>
#include <memory>
#include <vector>

namespace kinetra {

// Linear plane-wave network. Traveling waves are pressures in Pa, ports
// conserve acoustic volume velocity (m^3/s), and impedances are Pa s/m^3.
// Geometry and reference temperature are fixed for the life of a network.
class AcousticNetwork {
public:
    explicit AcousticNetwork(int rate);
    int junction(double volume = 0);
    int radiation(double radius, double soundSpeed);
    int resistance();
    int tube(int left, int right, double length, double diameter, double temperature,
             bool wallLoss = true, double darcy = 0);
    void setSource(int node, double volumeFlow, double admittance = 0);
    void setResistance(int node, double resistance);
    void setMeanMassFlow(int tube, double kgPerSecond);
    void validate();
    void step();
    [[nodiscard]] double pressure(int node) const;
    [[nodiscard]] double outletFlow(int node) const;
    [[nodiscard]] double planarLimitHz() const { return planarLimitHz_; }
    [[nodiscard]] static double impedance(double diameter, double temperature);

private:
    struct Lowpass {
        double b0{1}, a1{}, previousInput{}, previousOutput{};
        bool bypass{true};
        void configure(double cutoff, int rate);
        double process(double input);
    };
    struct Delay {
        struct WallLoss {
            Lowpass lowpass;
            double highGain{};
            double process(double input) {
                return highGain * input + (1 - highGain) * lowpass.process(input);
            }
        };
        std::vector<double> samples;
        std::size_t position{};
        double fractionalCoefficient{}, previousInput{}, previousOutput{};
        bool fractional{};
        std::vector<WallLoss> losses;
        void configure(double delaySamples);
        double receive();
        void send(double value);
    };
    struct Duct {
        std::array<Delay, 2> propagation;
        std::array<double, 2> incoming{}, outgoing{};
        double admittance{}, dragPerMassFlow{}, damping{1};
    };
    struct Port { int tube, end; };
    enum class NodeType { junction, radiation, resistance };
    struct Node {
        NodeType type{NodeType::junction};
        std::vector<Port> ports;
        double compliance{}, source{}, sourceAdmittance{}, seriesResistance{};
        double pressure{}, previousFlow{}, outletFlow{};
        Lowpass reflection;
    };
    int rate_;
    bool validated_{};
    double planarLimitHz_{1e9};
    std::vector<Duct> ducts_;
    std::vector<Node> nodes_;
};

// Geometry-derived exhaust network driven by the accepted cylinder valve
// mass flux and lift. This is a separate acoustic calculation on a frozen
// temperature profile, with mean-flow-dependent passive losses.
class ExhaustWaveguide {
public:
    ExhaustWaveguide(const EngineConfig& config, int rate, double hotTemperature, double outletTemperature);
    [[nodiscard]] std::array<double, 2> process(
        const std::array<double, EngineState::maxAcousticCylinders>& massFlow,
        const std::array<double, EngineState::maxAcousticCylinders>& lift,
        const std::array<double, 2>& outletMassFlow);
    [[nodiscard]] double planarLimitHz() const { return network_.planarLimitHz(); }

private:
    struct LossPath { int tube; int flowIndex; };
    AcousticNetwork network_;
    int rate_;
    double hotDensity_, hotSound_, tailArea_, catalystLoss_;
    double meanWeight_;
    ValveTiming valve_;
    double valveDischarge_;
    std::vector<int> valveNodes_;
    std::array<int, 2> outlets_{-1, -1}, catalysts_{-1, -1};
    std::vector<LossPath> dragPaths_;
    std::array<double, EngineState::maxAcousticCylinders + 2> meanMass_{};
    int lossCountdown_{};
};

} // namespace kinetra
