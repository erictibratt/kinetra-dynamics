#include "kinetra/acoustic_waveguide.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace kinetra {
namespace {

double area(double diameter) { return pi * diameter * diameter / 4; }
double density(double temperature) { return atmosphere / (gasR * temperature); }
double sound(double temperature) { return std::sqrt(gammaGas * gasR * temperature); }

void positive(double value, const char* message) {
    if (!(std::isfinite(value) && value > 0)) throw std::invalid_argument(message);
}
void nonnegative(double value, const char* message) {
    if (!(std::isfinite(value) && value >= 0)) throw std::invalid_argument(message);
}

} // namespace

AcousticNetwork::AcousticNetwork(int rate) : rate_(rate) {
    if (rate < 48000 || rate > 192000) throw std::invalid_argument("waveguide sample rate out of range");
}

void AcousticNetwork::Lowpass::configure(double cutoff, int rate) {
    positive(cutoff, "invalid waveguide cutoff");
    const double k = std::tan(pi * std::min(cutoff, 0.499 * rate) / rate);
    b0 = k / (1 + k);
    a1 = (k - 1) / (k + 1);
    bypass = false;
}

double AcousticNetwork::Lowpass::process(double input) {
    if (bypass) return input;
    const double output = b0 * (input + previousInput) - a1 * previousOutput;
    previousInput = input;
    previousOutput = output;
    return output;
}

void AcousticNetwork::Delay::configure(double delaySamples) {
    if (!(std::isfinite(delaySamples) && delaySamples >= 1 && delaySamples < 100000))
        throw std::invalid_argument("waveguide tube transit must be at least one internal sample");
    const auto whole = static_cast<std::size_t>(std::floor(delaySamples));
    const double fraction = delaySamples - whole;
    samples.assign(whole, 0.0);
    fractional = fraction > 1e-8;
    fractionalCoefficient = (1 - fraction) / (1 + fraction);
}

double AcousticNetwork::Delay::receive() {
    double value = samples[position];
    if (fractional) {
        // First-order Thiran allpass: unity magnitude, exact low-frequency
        // fractional group delay, passive for fixed fractional delay.
        const double output = fractionalCoefficient * value + previousInput -
                              fractionalCoefficient * previousOutput;
        previousInput = value;
        previousOutput = output;
        value = output;
    }
    for (auto& loss : losses) value = loss.process(value);
    return value;
}

void AcousticNetwork::Delay::send(double value) {
    samples[position] = value;
    if (++position == samples.size()) position = 0;
}

int AcousticNetwork::junction(double volume) {
    nonnegative(volume, "invalid acoustic compliance volume");
    Node node;
    node.compliance = volume / (gammaGas * atmosphere);
    nodes_.push_back(std::move(node));
    validated_ = false;
    return static_cast<int>(nodes_.size()) - 1;
}

int AcousticNetwork::radiation(double radius, double soundSpeed) {
    positive(radius, "invalid acoustic outlet radius");
    positive(soundSpeed, "invalid acoustic outlet sound speed");
    Node node;
    node.type = NodeType::radiation;
    // Same causal low-frequency reflection approximation as the CFD boundary.
    // R(s)=-1/(1+s*tau), with low-frequency end correction 0.6133*a.
    const double tau = 2 * 0.6133 * radius / soundSpeed;
    node.reflection.configure(1 / (2 * pi * tau), rate_);
    nodes_.push_back(std::move(node));
    validated_ = false;
    return static_cast<int>(nodes_.size()) - 1;
}

int AcousticNetwork::resistance() {
    Node node;
    node.type = NodeType::resistance;
    nodes_.push_back(std::move(node));
    validated_ = false;
    return static_cast<int>(nodes_.size()) - 1;
}

double AcousticNetwork::impedance(double diameter, double temperature) {
    positive(diameter, "invalid acoustic diameter");
    positive(temperature, "invalid acoustic temperature");
    return density(temperature) * sound(temperature) / area(diameter);
}

int AcousticNetwork::tube(int left, int right, double length, double diameter, double temperature,
                          bool wallLoss, double darcy) {
    positive(length, "invalid acoustic tube length");
    nonnegative(darcy, "invalid acoustic duct friction");
    if (left == right) throw std::invalid_argument("acoustic tube requires distinct nodes");
    auto& leftNode = nodes_.at(left);
    auto& rightNode = nodes_.at(right);
    const double z = impedance(diameter, temperature);
    const double c = sound(temperature), rho = density(temperature);
    Duct duct;
    duct.admittance = 1 / z;
    // Linearize Darcy pressure loss about the slowly varying mean mass flow.
    // Its plane-wave amplitude factor is exp(-f L |u|/(2 D c)).
    duct.dragPerMassFlow = darcy * length / (2 * diameter * c * rho * area(diameter));
    for (auto& direction : duct.propagation) {
        direction.configure(length / c * rate_);
        if (wallLoss) {
            // Kirchhoff thin-boundary-layer transfer approximation at 2 kHz.
            // A passive shelf matches both exp(-alpha L) and its phase lag at
            // the anchor. Cascading shelves for long ducts avoids each short
            // section adding the much larger phase lag of a plain lowpass.
            constexpr double anchor = 2000;
            const double viscosity = 1.81e-5 * std::pow(temperature / 293.15, 0.7);
            const double alpha = std::sqrt(pi * anchor * viscosity / rho) *
                (1 + (gammaGas - 1) / std::sqrt(0.71)) / (diameter * 0.5 * c);
            const double attenuation = alpha * length;
            const int stages = std::max(1, static_cast<int>(std::ceil(attenuation / 0.25)));
            const double a = attenuation / stages;
            const double real = std::exp(-a) * std::cos(a);
            const double imag = -std::exp(-a) * std::sin(a);
            // H(jw)=(1+j*x*g)/(1+j*x), solve for shelf gain and corner.
            const double x = (1 - real) / -imag;
            const double highGain = real + imag / x;
            const double cutoff = rate_ / pi * std::atan(std::tan(pi * anchor / rate_) / x);
            for (int i = 0; i < stages; ++i) {
                Delay::WallLoss loss;
                loss.highGain = highGain;
                loss.lowpass.configure(cutoff, rate_);
                direction.losses.push_back(loss);
            }
        }
    }
    planarLimitHz_ = std::min(planarLimitHz_, 1.841 * c / (pi * diameter));
    const int index = static_cast<int>(ducts_.size());
    ducts_.push_back(std::move(duct));
    leftNode.ports.push_back({index, 0});
    rightNode.ports.push_back({index, 1});
    validated_ = false;
    return index;
}

void AcousticNetwork::setSource(int node, double volumeFlow, double admittance) {
    auto& n = nodes_.at(node);
    if (n.type != NodeType::junction) throw std::logic_error("acoustic source must be a junction");
    if (!std::isfinite(volumeFlow)) throw std::invalid_argument("invalid acoustic source");
    nonnegative(admittance, "invalid acoustic source admittance");
    n.source = volumeFlow;
    n.sourceAdmittance = admittance;
}

void AcousticNetwork::setResistance(int node, double resistance) {
    auto& n = nodes_.at(node);
    if (n.type != NodeType::resistance) throw std::logic_error("expected acoustic series resistance");
    nonnegative(resistance, "invalid acoustic resistance");
    n.seriesResistance = resistance;
}

void AcousticNetwork::setMeanMassFlow(int tube, double kgPerSecond) {
    auto& duct = ducts_.at(tube);
    if (!std::isfinite(kgPerSecond)) throw std::invalid_argument("invalid mean acoustic flow");
    duct.damping = std::exp(-duct.dragPerMassFlow * std::abs(kgPerSecond));
}

void AcousticNetwork::validate() {
    if (nodes_.empty()) throw std::invalid_argument("empty acoustic network");
    for (const auto& node : nodes_) {
        if (node.ports.empty() ||
            (node.type == NodeType::radiation && node.ports.size() != 1) ||
            (node.type == NodeType::resistance && node.ports.size() != 2))
            throw std::invalid_argument("invalid acoustic network port count");
    }
    validated_ = true;
}

void AcousticNetwork::step() {
    if (!validated_) throw std::logic_error("acoustic network must be validated before stepping");
    // Every tube has a positive delay, so all incoming waves are known
    // before scattering at any junction. No implicit feedback iteration.
    for (auto& duct : ducts_) {
        for (int end = 0; end < 2; ++end)
            duct.incoming[end] = duct.propagation[1 - end].receive() * duct.damping;
    }
    for (auto& node : nodes_) {
        if (node.type == NodeType::radiation) {
            const auto port = node.ports[0];
            auto& duct = ducts_[port.tube];
            const double incident = duct.incoming[port.end];
            const double reflected = -node.reflection.process(incident);
            duct.outgoing[port.end] = reflected;
            node.pressure = incident + reflected;
            node.outletFlow = (incident - reflected) * duct.admittance;
        } else if (node.type == NodeType::resistance) {
            const auto left = node.ports[0], right = node.ports[1];
            auto& a = ducts_[left.tube];
            auto& b = ducts_[right.tube];
            const double z1 = 1 / a.admittance, z2 = 1 / b.admittance;
            const double incident1 = a.incoming[left.end], incident2 = b.incoming[right.end];
            const double flow = 2 * (incident1 - incident2) / (z1 + z2 + node.seriesResistance);
            a.outgoing[left.end] = incident1 - z1 * flow;
            b.outgoing[right.end] = incident2 + z2 * flow;
        } else {
            double injected = node.source;
            double admittance = node.sourceAdmittance;
            for (const auto port : node.ports) {
                const auto& duct = ducts_[port.tube];
                admittance += duct.admittance;
                injected += 2 * duct.admittance * duct.incoming[port.end];
            }
            // Trapezoidal companion of C dp/dt = flow into the collector.
            // At zero C this reduces to the lossless parallel scattering rule.
            const double companion = 2 * rate_ * node.compliance;
            const double pressure = (injected + companion * node.pressure + node.previousFlow) /
                                    (admittance + companion);
            node.previousFlow = node.compliance > 0 ? injected - admittance * pressure : 0;
            node.pressure = pressure;
            for (const auto port : node.ports) {
                auto& duct = ducts_[port.tube];
                duct.outgoing[port.end] = pressure - duct.incoming[port.end];
            }
        }
    }
    for (auto& duct : ducts_)
        for (int end = 0; end < 2; ++end)
            duct.propagation[end].send(duct.outgoing[end]);
}

double AcousticNetwork::pressure(int node) const { return nodes_.at(node).pressure; }
double AcousticNetwork::outletFlow(int node) const { return nodes_.at(node).outletFlow; }

ExhaustWaveguide::ExhaustWaveguide(const EngineConfig& cfg, int rate, double hotTemperature, double outletTemperature)
    : network_(rate), rate_(rate), hotDensity_(density(hotTemperature)), hotSound_(sound(hotTemperature)),
      tailArea_(area(cfg.tailDiameter)), catalystLoss_(cfg.catalyticLoss),
      meanWeight_(1 - std::exp(-1.0 / (0.15 * rate))), valve_(cfg.exhaust), valveDischarge_(cfg.exhaustDischarge) {
    cfg.validate();
    positive(hotTemperature, "invalid waveguide hot temperature");
    positive(outletTemperature, "invalid waveguide outlet temperature");
    std::array<int, 2> collectors{-1, -1};
    for (const int bank : cfg.banks) {
        if (collectors[bank] < 0) collectors[bank] = network_.junction(cfg.collectorVolume);
        const int node = network_.junction();
        const int cylinder = static_cast<int>(valveNodes_.size());
        valveNodes_.push_back(node);
        const int duct = network_.tube(node, collectors[bank], cfg.exhaustRunner,
                                      cfg.exhaustDiameter, hotTemperature, true, cfg.exhaustFriction);
        dragPaths_.push_back({duct, cylinder});
    }
    for (int bank = 0; bank < 2; ++bank) {
        if (collectors[bank] < 0) continue;
        const int branchEnd = network_.junction(); // sealed side branch
        network_.tube(collectors[bank], branchEnd, cfg.resonatorLength, cfg.resonatorDiameter, hotTemperature);
        outlets_[bank] = network_.radiation(cfg.tailDiameter * 0.5, sound(outletTemperature));
        // Midpoint area/temperature approximation of the same smooth expansion
        // used by Engine. Place the catalyst at the 1/6-length interface.
        const double fastest = sound(std::max(hotTemperature, outletTemperature));
        const int maxSections = static_cast<int>(std::floor(cfg.tailLength * rate / fastest));
        const int desired = std::max(6, static_cast<int>(std::ceil(cfg.tailLength / 0.04)));
        const int sections = std::min((desired + 5) / 6 * 6, maxSections / 6 * 6);
        if (sections < 6) throw std::invalid_argument("tail too short to resolve waveguide catalyst sections");
        int upstream = collectors[bank];
        for (int section = 0; section < sections; ++section) {
            const double f = (section + 0.5) / sections;
            const double x = 2 * (f - 0.67) * cfg.tailLength;
            double sectionArea = tailArea_;
            if (std::abs(x) < cfg.mufflerLength)
                sectionArea += (area(cfg.mufflerDiameter) - tailArea_) *
                               (0.5 + 0.5 * std::cos(pi * x / cfg.mufflerLength));
            const double diameter = std::sqrt(4 * sectionArea / pi);
            const double temperature = std::lerp(hotTemperature, outletTemperature, f);
            int downstream;
            if (section + 1 == sections) downstream = outlets_[bank];
            else if (section + 1 == sections / 6) {
                downstream = network_.resistance();
                catalysts_[bank] = downstream;
            } else downstream = network_.junction();
            const int duct = network_.tube(upstream, downstream, cfg.tailLength / sections,
                                          diameter, temperature, true, cfg.exhaustFriction);
            dragPaths_.push_back({duct, EngineState::maxAcousticCylinders + bank});
            upstream = downstream;
        }
    }
    if (cfg.crossover == 1) {
        network_.tube(collectors[0], collectors[1], cfg.crossoverLength, cfg.crossoverDiameter, hotTemperature);
    } else if (cfg.crossover == 2) {
        const int merged = network_.junction(area(cfg.crossoverDiameter) * 0.065);
        for (int bank = 0; bank < 2; ++bank)
            network_.tube(collectors[bank], merged, cfg.crossoverLength * 0.5, cfg.crossoverDiameter, hotTemperature);
    }
    network_.validate();
}

std::array<double, 2> ExhaustWaveguide::process(
    const std::array<double, EngineState::maxAcousticCylinders>& massFlow,
    const std::array<double, EngineState::maxAcousticCylinders>& lift,
    const std::array<double, 2>& outletMassFlow) {
    for (std::size_t i = 0; i < valveNodes_.size(); ++i) {
        meanMass_[i] += meanWeight_ * (massFlow[i] - meanMass_[i]);
        const double effectiveArea = valveDischarge_ * valveArea(valve_, std::max(0.0, lift[i]));
        // Norton approximation of the CFD flux source with a passive
        // time-varying valve throat admittance into a reservoir.
        network_.setSource(valveNodes_[i], massFlow[i] / hotDensity_, effectiveArea / (hotDensity_ * hotSound_));
    }
    for (int bank = 0; bank < 2; ++bank) {
        auto& mean = meanMass_[EngineState::maxAcousticCylinders + bank];
        mean += meanWeight_ * (outletMassFlow[bank] - mean);
    }
    if (lossCountdown_-- <= 0) {
        lossCountdown_ = rate_ / 1000;
        for (const auto path : dragPaths_) network_.setMeanMassFlow(path.tube, meanMass_[path.flowIndex]);
        for (int bank = 0; bank < 2; ++bank)
            if (catalysts_[bank] >= 0)
                network_.setResistance(catalysts_[bank], catalystLoss_ *
                    std::abs(meanMass_[EngineState::maxAcousticCylinders + bank]) / (tailArea_ * tailArea_));
    }
    network_.step();
    std::array<double, 2> result{};
    for (int bank = 0; bank < 2; ++bank)
        if (outlets_[bank] >= 0) {
            result[bank] = network_.outletFlow(outlets_[bank]);
            if (!std::isfinite(result[bank])) throw std::runtime_error("nonfinite waveguide outlet flow");
        }
    return result;
}
} // namespace kinetra
