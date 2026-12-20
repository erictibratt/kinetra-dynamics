#pragma once

#include "kinetra/gas.hpp"
#include <array>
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

// CPU SIMD geometry is packed once when the mesh is configured. The scalar
// and CUDA solvers continue to use the same PipeCell values.
struct PipeCellColumns {
    std::array<double, 4> areaLeft{}, areaRight{}, inverseVolume{};
    std::array<double, 4> drag{}, heat{}, wallTemperature{};
};

KINETRA_HD inline Gas pipeRhs(Primitive center, PipeCell cell, Gas left, Gas right, bool variable = false) {
    const double force = -cell.drag * center.rho * center.u * fabs(center.u);
    return (left * cell.areaLeft - right * cell.areaRight) * cell.inverseVolume
        + Gas{0, force + center.p * (cell.areaRight - cell.areaLeft) * cell.inverseVolume,
              cell.heat * (cell.wallTemperature - center.temperature(variable)), 0};
}

KINETRA_HD inline double pipeRate(Primitive w, PipeCell cell, double dx, bool variable) {
    const double speed = fabs(w.u);
    return upper((speed + w.soundSpeed(variable)) / dx,
                 cell.drag * speed + cell.heat / (w.rho * w.heatCapacity(variable)));
}

KINETRA_HD inline Primitive outside(Primitive inner, Boundary edge, double direction, bool variable = false) {
    if (edge.type == BoundaryType::wall || edge.type == BoundaryType::prescribed) {
        inner.u = -inner.u;
        return inner;
    }
    if (edge.type == BoundaryType::ambient) return edge.reservoir;
    const auto reference = edge.reservoir;
    const double innerSpeed = inner.soundSpeed(variable);
    if (inner.u * direction >= innerSpeed) return inner;
    if (inner.u * direction <= -innerSpeed) return reference;
    if (edge.type == BoundaryType::pressureRelease) {
        const double ghostPressure = 2 * reference.p - inner.p;
        if (ghostPressure > 0) {
            inner.rho *= pow(ghostPressure / inner.p, 1 / inner.gamma(variable));
            inner.p = ghostPressure;
            return inner;
        }
        return reference;
    }
    // Linear characteristic matching about the reservoir. The outgoing invariant
    // comes from the pipe and the incoming invariant from the far field.
    const double impedance = reference.rho * reference.soundSpeed(variable);
    const double outgoing = (inner.p - reference.p) + direction * impedance * (inner.u - reference.u);
    const double incoming = edge.type==BoundaryType::radiation?edge.incomingPressure:0;
    const double p = reference.p + outgoing * 0.5 + incoming;
    if (!(p > 0)) return reference;
    const double velocity = reference.u + direction * (outgoing * 0.5 - incoming) / impedance;
    const auto entropyState = velocity * direction >= 0 ? inner : reference;
    return {entropyState.rho * pow(p / entropyState.p, 1 / entropyState.gamma(variable)),
            velocity, p, entropyState.freshFraction};
}

class Pipe {
public:
    Pipe(double length, int cells, double area, Primitive initial, bool variableGas = false);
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
    [[nodiscard]] Primitive at(int i) const { return primitive(state_[static_cast<std::size_t>(i)], variableGas_); }
    [[nodiscard]] Primitive stagedAt(int i) const { return primitive(end_[static_cast<std::size_t>(i)], variableGas_); }
    [[nodiscard]] bool variableGas() const { return variableGas_; }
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
    template<bool variable> void preparePrimitives(std::span<const Gas> q);
    template<bool variable> void evaluate(bool linear);
    template<bool variable> [[nodiscard]] bool stageFields(double dt, bool linear, StepLimit limit);
    void verifyBoundaries() const;
    double dx_{};
    std::vector<Gas> state_, trial_, end_, flux_;
    std::vector<PipeCell> cells_;
    std::vector<PipeCellColumns> cellColumns_;
    std::vector<Primitive> w_, slopes_;
    Gas finalLeft_, finalRight_;
    double wallHeat_{};
    double waveRate_{}, stagedWaveRate_{};
    bool variableGas_{};
    bool primitivesCurrent_{}, primitivesStaged_{};
};

} // namespace kinetra
