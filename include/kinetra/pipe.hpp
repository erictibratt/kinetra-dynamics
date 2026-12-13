#pragma once

#include "kinetra/gas.hpp"
#include <span>
#include <vector>

namespace kinetra {

enum class BoundaryType { wall, ambient, pressureRelease, anechoic, periodic, prescribed, radiation };
enum class StepLimit { deferred, prepareNext };

struct Boundary {
    BoundaryType type = BoundaryType::wall;
    Primitive reservoir{atmosphere / (gasR * roomTemperature), 0, atmosphere, 1};
    Gas flow{}; // Specified conserved flux per unit area, positive along the pipe.
    double incomingPressure{};
};

struct PipeCell {
    double areaLeft{}, areaRight{}, inverseVolume{};
    double drag{}, heat{}, wallTemperature{};
};

KINETRA_HD inline Gas pipeRhs(Primitive center, PipeCell cell, Gas left, Gas right) {
    const double force = -cell.drag * center.rho * center.u * fabs(center.u);
    return (left * cell.areaLeft - right * cell.areaRight) * cell.inverseVolume
        + Gas{0, force + center.p * (cell.areaRight - cell.areaLeft) * cell.inverseVolume,
              cell.heat * (cell.wallTemperature - center.temperature()), 0};
}

KINETRA_HD inline Primitive outside(Primitive inner, Boundary edge, double direction) {
    if (edge.type == BoundaryType::wall || edge.type == BoundaryType::prescribed) {
        inner.u = -inner.u;
        return inner;
    }
    if (edge.type == BoundaryType::ambient) return edge.reservoir;
    if (inner.u * direction >= inner.soundSpeed()) return inner;
    const auto reference = edge.reservoir;
    if (inner.u * direction <= -inner.soundSpeed()) return reference;
    if (edge.type == BoundaryType::pressureRelease) {
        const double ghostPressure = 2 * reference.p - inner.p;
        if (ghostPressure > 0) {
            inner.rho *= pow(ghostPressure / inner.p, 1 / gammaGas);
            inner.p = ghostPressure;
            return inner;
        }
        return reference;
    }
    // Linear characteristic matching about the reservoir. The outgoing invariant
    // comes from the pipe and the incoming invariant from the far field.
    const double impedance = reference.rho * reference.soundSpeed();
    const double outgoing = (inner.p - reference.p) + direction * impedance * (inner.u - reference.u);
    const double incoming = edge.type==BoundaryType::radiation?edge.incomingPressure:0;
    const double p = reference.p + outgoing * 0.5 + incoming;
    if (!(p > 0)) return reference;
    const double velocity = reference.u + direction * (outgoing * 0.5 - incoming) / impedance;
    const auto entropyState = velocity * direction >= 0 ? inner : reference;
    return {entropyState.rho * pow(p / entropyState.p, 1 / gammaGas), velocity, p, entropyState.freshFraction};
}

class Pipe {
public:
    Pipe(double length, int cells, double area, Primitive initial);
    void setGeometry(std::span<const double> faceArea, double friction = 0,
                     double heatTransfer = 0, double wallTemperature = roomTemperature,
                     std::span<const double> localLoss = {});
    void fill(Primitive initial);
    [[nodiscard]] double stableStep(double cfl = 0.44) const;
    // Adaptive callers can prepare the next CFL bound for publication at commit.
    [[nodiscard]] bool stage(double dt, bool linear = true, StepLimit limit = StepLimit::deferred);
    void commit();
    void advance(double dt);
    [[nodiscard]] Gas integral() const;
    [[nodiscard]] Primitive at(int i) const { return primitive(state_[static_cast<std::size_t>(i)]); }
    [[nodiscard]] int size() const { return static_cast<int>(state_.size()); }
    [[nodiscard]] double dx() const { return dx_; }
    [[nodiscard]] double length() const { return dx_ * size(); }
    [[nodiscard]] double area(int face) const;
    [[nodiscard]] std::span<const Gas> state() const { return state_; }
    [[nodiscard]] std::span<const PipeCell> cells() const { return cells_; }
    void set(int i, Primitive w);
    void replaceState(std::span<const Gas> state);
    [[nodiscard]] Gas fluxLeft() const { return finalLeft_; }
    [[nodiscard]] Gas fluxRight() const { return finalRight_; }
    [[nodiscard]] double wallHeat() const { return wallHeat_; }
    Boundary left, right;
    unsigned firstOrderSteps{};
    unsigned rejectedSteps{};

private:
    void evaluate(std::span<const Gas> q, bool linear);
    void verifyBoundaries() const;
    double dx_{};
    std::vector<Gas> state_, trial_, end_, flux_;
    std::vector<PipeCell> cells_;
    std::vector<Primitive> w_, slopes_;
    Gas finalLeft_, finalRight_;
    double wallHeat_{};
    double waveRate_{}, stagedWaveRate_{};
};

} // namespace kinetra
