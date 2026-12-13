#include "kinetra/pipe.hpp"
#include "kinetra/mechanics.hpp"

#include <algorithm>
#include <stdexcept>

namespace kinetra {

Pipe::Pipe(double length, int cells, double area, Primitive initial) {
    if (cells < 4 || !(length > 0) || !std::isfinite(length) || !physical(conservative(initial)))
        throw std::invalid_argument("invalid pipe dimensions or initial state");
    dx_ = length / cells;
    state_.resize(cells, conservative(initial));
    trial_.resize(cells);
    end_.resize(cells);
    cells_.resize(cells);
    w_.resize(cells);
    slopes_.resize(cells);
    flux_.resize(static_cast<std::size_t>(cells) + 1);
    const std::vector<double> faces(flux_.size(), area);
    setGeometry(faces);
}

void Pipe::setGeometry(std::span<const double> faceArea, double friction, double heatTransfer,
                       double wallTemperature, std::span<const double> localLoss) {
    if (faceArea.size() != flux_.size() || (!localLoss.empty() && localLoss.size() != cells_.size())
        || !(friction >= 0 && heatTransfer >= 0 && wallTemperature > 0))
        throw std::invalid_argument("invalid pipe geometry or wall source");
    for (double area : faceArea) {
        if (!(area > 0) || !std::isfinite(area)) throw std::invalid_argument("invalid face area");
    }
    for (double loss : localLoss) {
        if (!(loss >= 0) || !std::isfinite(loss)) throw std::invalid_argument("invalid local loss");
    }
    for (std::size_t i = 0; i < cells_.size(); ++i) {
        const double area = 0.5 * (faceArea[i] + faceArea[i + 1]);
        const double diameter = std::sqrt(4 * area / pi);
        const double drag = friction / (2 * diameter) + (localLoss.empty() ? 0 : localLoss[i] / (2 * dx_));
        const double heat = heatTransfer * pi * diameter / area;
        cells_[i] = {faceArea[i], faceArea[i + 1], 1 / (area * dx_), drag, heat, wallTemperature};
    }
}

void Pipe::fill(Primitive initial) {
    const auto value = conservative(initial);
    if (!physical(value)) throw std::invalid_argument("invalid pipe state");
    std::fill(state_.begin(), state_.end(), value);
}

void Pipe::set(int i, Primitive w) {
    const auto value = conservative(w);
    if (!physical(value)) throw std::invalid_argument("invalid pipe cell state");
    state_.at(static_cast<std::size_t>(i)) = value;
}

double Pipe::area(int face) const {
    return face == size() ? cells_.back().areaRight : cells_.at(static_cast<std::size_t>(face)).areaLeft;
}

double Pipe::stableStep(double cfl) const {
    double rate = 0;
    for (std::size_t i = 0; i < state_.size(); ++i) {
        const auto w = primitive(state_[i]);
        const auto cell = cells_[i];
        rate = std::max(rate, (std::abs(w.u) + w.soundSpeed()) / dx_);
        rate = std::max(rate, cell.drag * std::abs(w.u) + cell.heat / (w.rho * cvGas));
    }
    return cfl / rate;
}

Gas Pipe::integral() const {
    Gas sum{};
    for (std::size_t i = 0; i < state_.size(); ++i) sum += state_[i] * (1 / cells_[i].inverseVolume);
    return sum;
}

void Pipe::verifyBoundaries() const {
    if ((left.type == BoundaryType::periodic) != (right.type == BoundaryType::periodic))
        throw std::invalid_argument("periodicity requires both ends");
    if (left.type == BoundaryType::periodic && area(0) != area(size()))
        throw std::invalid_argument("periodic faces require equal areas");
}

void Pipe::evaluate(std::span<const Gas> q, bool linear) {
    const int n = size();
    for (int i = 0; i < n; ++i) w_[i] = primitive(q[i]);
    const bool periodic = left.type == BoundaryType::periodic;
    const auto ghostL = periodic ? w_.back() : outside(w_.front(), left, -1);
    const auto ghostR = periodic ? w_.front() : outside(w_.back(), right, 1);
    if (linear) {
        slopes_.front() = slope(ghostL, w_.front(), w_[1]);
        for (int i = 1; i < n - 1; ++i) slopes_[i] = slope(w_[i - 1], w_[i], w_[i + 1]);
        slopes_.back() = slope(w_[n - 2], w_.back(), ghostR);
    }
    auto face = [&](int i, double offset) { return linear ? reconstruct(w_[i], slopes_[i], offset) : w_[i]; };
    for (int i = 1; i < n; ++i) flux_[i] = hllc(face(i - 1, 0.5), face(i, -0.5));
    if (periodic) {
        flux_[0] = flux_[n] = hllc(face(n - 1, 0.5), face(0, -0.5));
    } else {
        const auto innerL = face(0, -0.5), innerR = face(n - 1, 0.5);
        flux_[0] = left.type == BoundaryType::prescribed ? left.flow : hllc(outside(innerL, left, -1), innerL);
        flux_[n] = right.type == BoundaryType::prescribed ? right.flow : hllc(innerR, outside(innerR, right, 1));
    }
}

bool Pipe::stage(double dt, bool linear) {
    verifyBoundaries();
    bool valid = true;
    evaluate(state_, linear);
    finalLeft_ = flux_.front() * 0.5;
    finalRight_ = flux_.back() * 0.5;
    wallHeat_ = 0;
    for (std::size_t i = 0; i < state_.size(); ++i) {
        const auto& cell = cells_[i];
        const auto rhs = pipeRhs(w_[i], cell, flux_[i], flux_[i + 1]);
        trial_[i] = state_[i] + rhs * dt;
        if (cell.heat != 0) wallHeat_ += cell.heat * (cell.wallTemperature - w_[i].temperature()) / cell.inverseVolume;
        valid &= physical(trial_[i]);
    }
    if (!valid) return false;
    evaluate(trial_, linear);
    finalLeft_ += flux_.front() * 0.5;
    finalRight_ += flux_.back() * 0.5;
    for (std::size_t i = 0; i < state_.size(); ++i) {
        const auto& cell = cells_[i];
        end_[i] = (state_[i] + trial_[i] + pipeRhs(w_[i], cell, flux_[i], flux_[i + 1]) * dt) * 0.5;
        if (cell.heat != 0) wallHeat_ += cell.heat * (cell.wallTemperature - w_[i].temperature()) / cell.inverseVolume;
        valid &= physical(end_[i]);
    }
    wallHeat_ *= 0.5 * dt;
    return valid;
}

void Pipe::commit() { state_.swap(end_); }

void Pipe::advance(double dt) {
    if (!(dt > 0 && std::isfinite(dt))) throw std::invalid_argument("invalid pipe timestep");
    double elapsed = 0;
    while (elapsed < dt) {
        double step = std::min(dt - elapsed, stableStep());
        for (int attempts = 0; !stage(step); ++attempts) {
            if (stage(step, false)) { ++firstOrderSteps; break; }
            if (attempts == 14) throw std::runtime_error("pipe positivity retries exhausted");
            ++rejectedSteps;
            step *= 0.5;
        }
        commit();
        elapsed += step;
    }
}

} // namespace kinetra
