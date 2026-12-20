#include "kinetra/pipe.hpp"
#include "kinetra/mechanics.hpp"

#include <algorithm>
#include <stdexcept>
#if defined(KINETRA_ENABLE_AVX2) && defined(_MSC_VER)
#include <intrin.h>
#endif

namespace kinetra {

#ifdef KINETRA_ENABLE_AVX2
int pipePrimitiveAvx2(const Gas* state,Primitive* primitive,int cells,bool variable);
void pipeSlopesAvx2(const Primitive* state,Primitive* slopes,int cells,bool variable);
int pipeFluxAvx2(const Primitive* state,const Primitive* slopes,Gas* flux,int count,bool variable);
int pipeRkAvx2(Primitive* w,const PipeCellColumns* cells,const Gas* flux,const Gas* source,
               const Gas* initial,Gas* output,int count,double dt,bool& valid,double& heat,
               double dx,double* nextRate,bool variable);
int pipeCflAvx2(const Gas* state,const PipeCellColumns* cells,int count,double dx,double& rate,bool variable);

namespace {
bool avx2Supported() {
#ifdef _MSC_VER
    int data[4]{};
    __cpuid(data,0);
    if(data[0]<7) return false;
    __cpuid(data,1);
    if((data[2]&0x18000000)!=0x18000000||(_xgetbv(0)&6)!=6) return false;
    __cpuidex(data,7,0);
    return (data[1]&0x20)!=0;
#else
    return __builtin_cpu_supports("avx2");
#endif
}
} // namespace
#endif

Pipe::Pipe(double length, int cells, double area, Primitive initial, bool variableGas) : variableGas_(variableGas) {
    const auto value = conservative(initial, variableGas_);
    if (cells < 4 || !(length > 0) || !std::isfinite(length) || !physical(value))
        throw std::invalid_argument("invalid pipe dimensions or initial state");
    dx_ = length / cells;
    state_.resize(cells, value);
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
        || !(friction >= 0 && heatTransfer >= 0 && wallTemperature > 0)
        || !std::isfinite(friction) || !std::isfinite(heatTransfer) || !std::isfinite(wallTemperature))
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
#ifdef KINETRA_ENABLE_AVX2
    cellColumns_.resize(cells_.size() / 4);
    for (std::size_t i = 0; i < cellColumns_.size() * 4; ++i) {
        const auto& cell = cells_[i];
        auto& columns = cellColumns_[i / 4];
        const auto lane = i % 4;
        columns.areaLeft[lane] = cell.areaLeft;
        columns.areaRight[lane] = cell.areaRight;
        columns.inverseVolume[lane] = cell.inverseVolume;
        columns.drag[lane] = cell.drag;
        columns.heat[lane] = cell.heat;
        columns.wallTemperature[lane] = cell.wallTemperature;
    }
#endif
    waveRate_ = stagedWaveRate_ = 0;
}

void Pipe::fill(Primitive initial) {
    const auto value = conservative(initial, variableGas_);
    if (!physical(value)) throw std::invalid_argument("invalid pipe state");
    std::fill(state_.begin(), state_.end(), value);
    waveRate_ = 0;
    primitivesCurrent_ = primitivesStaged_ = false;
}

void Pipe::set(int i, Primitive w) {
    const auto value = conservative(w, variableGas_);
    if (!physical(value)) throw std::invalid_argument("invalid pipe cell state");
    state_.at(static_cast<std::size_t>(i)) = value;
    waveRate_ = 0;
    primitivesCurrent_ = primitivesStaged_ = false;
}

void Pipe::replaceState(std::span<const Gas> state) {
    if (state.size()!=state_.size()||!std::all_of(state.begin(),state.end(),physical))
        throw std::invalid_argument("invalid pipe field size or state");
    std::copy(state.begin(),state.end(),state_.begin());
    waveRate_ = 0;
    primitivesCurrent_ = primitivesStaged_ = false;
}

double Pipe::area(int face) const {
    return face == size() ? cells_.back().areaRight : cells_.at(static_cast<std::size_t>(face)).areaLeft;
}

double Pipe::stableStep(double cfl) const {
    if (waveRate_ > 0) return cfl / waveRate_;
    double rate = 0;
    std::size_t first=0;
#ifdef KINETRA_ENABLE_AVX2
    static const bool avx2=avx2Supported();
    if(avx2) first=pipeCflAvx2(state_.data(),cellColumns_.data(),size(),dx_,rate,variableGas_);
#endif
    for (std::size_t i = first; i < state_.size(); ++i)
        rate = std::max(rate, pipeRate(primitive(state_[i], variableGas_), cells_[i], dx_, variableGas_));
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

template<bool variable> void Pipe::preparePrimitives(std::span<const Gas> q) {
    const int n = size();
    int primitiveStart = 0;
#ifdef KINETRA_ENABLE_AVX2
    static const bool avx2 = avx2Supported();
    if (avx2) primitiveStart = pipePrimitiveAvx2(q.data(), w_.data(), n, variable);
#endif
    for (int i = primitiveStart; i < n; ++i) w_[i] = primitive(q[i], variable);
}

template<bool variable> void Pipe::evaluate(bool linear) {
    const int n = size();
#ifdef KINETRA_ENABLE_AVX2
    static const bool avx2 = avx2Supported();
#endif
    const bool periodic = left.type == BoundaryType::periodic;
    const auto ghostL = periodic ? w_.back() : outside(w_.front(), left, -1, variable);
    const auto ghostR = periodic ? w_.front() : outside(w_.back(), right, 1, variable);
    if (linear) {
        slopes_.front() = slope(ghostL, w_.front(), w_[1], variable);
#ifdef KINETRA_ENABLE_AVX2
        if (avx2) pipeSlopesAvx2(w_.data(), slopes_.data(), n, variable);
        else
#endif
        for (int i = 1; i < n - 1; ++i) slopes_[i] = slope(w_[i - 1], w_[i], w_[i + 1], variable);
        slopes_.back() = slope(w_[n - 2], w_.back(), ghostR, variable);
    }
    auto face = [&](int i, double offset) { return linear ? reconstruct(w_[i], slopes_[i], offset, variable) : w_[i]; };
    int first=1;
#ifdef KINETRA_ENABLE_AVX2
    if(avx2&&n>=5) first+=pipeFluxAvx2(w_.data(),linear?slopes_.data():nullptr,flux_.data()+1,n-1,variable);
#endif
    for (int i = first; i < n; ++i) flux_[i] = hllc(face(i - 1, 0.5), face(i, -0.5), variable);
    if (periodic) {
        flux_[0] = flux_[n] = hllc(face(n - 1, 0.5), face(0, -0.5), variable);
    } else {
        if (left.type == BoundaryType::prescribed) flux_[0] = left.flow;
        else {
            const auto inner = face(0, -0.5);
            flux_[0] = hllc(outside(inner, left, -1, variable), inner, variable);
        }
        if (right.type == BoundaryType::prescribed) flux_[n] = right.flow;
        else {
            const auto inner = face(n - 1, 0.5);
            flux_[n] = hllc(inner, outside(inner, right, 1, variable), variable);
        }
    }
}

bool Pipe::stage(double dt, bool linear, StepLimit limit) {
    if (!(dt>0&&std::isfinite(dt))) throw std::invalid_argument("invalid integration timestep");
    verifyBoundaries();
    return variableGas_ ? stageFields<true>(dt, linear, limit) : stageFields<false>(dt, linear, limit);
}

template<bool variable> bool Pipe::stageFields(double dt, bool linear, StepLimit limit) {
    bool valid = true;
    if (!primitivesCurrent_) preparePrimitives<variable>(state_);
    // Both RK stages also prepare their output primitives. The cache is only
    // associated with committed gas after commit, never after a rejected step.
    primitivesCurrent_ = primitivesStaged_ = false;
    evaluate<variable>(linear);
    finalLeft_ = flux_.front() * 0.5;
    finalRight_ = flux_.back() * 0.5;
    wallHeat_ = 0;
    stagedWaveRate_ = 0;
    std::size_t first=0;
#ifdef KINETRA_ENABLE_AVX2
    static const bool avx2=avx2Supported();
    if(avx2) first=pipeRkAvx2(w_.data(),cellColumns_.data(),flux_.data(),state_.data(),nullptr,trial_.data(),size(),dt,valid,wallHeat_,dx_,nullptr,variable);
#endif
    for (std::size_t i = first; i < state_.size(); ++i) {
        const auto& cell = cells_[i];
        const auto rhs = pipeRhs(w_[i], cell, flux_[i], flux_[i + 1], variable);
        trial_[i] = state_[i] + rhs * dt;
        if (cell.heat != 0) wallHeat_ += cell.heat * (cell.wallTemperature - w_[i].temperature(variable)) / cell.inverseVolume;
        const bool admissible = physical(trial_[i]);
        valid &= admissible;
        if (admissible) w_[i] = primitive(trial_[i], variable);
    }
    if (!valid) return false;
    evaluate<variable>(linear);
    finalLeft_ += flux_.front() * 0.5;
    finalRight_ += flux_.back() * 0.5;
    const bool prepareNext = limit == StepLimit::prepareNext;
    first=0;
#ifdef KINETRA_ENABLE_AVX2
    if(avx2) first=pipeRkAvx2(w_.data(),cellColumns_.data(),flux_.data(),trial_.data(),state_.data(),end_.data(),size(),dt,valid,wallHeat_,
                                  dx_,prepareNext ? &stagedWaveRate_ : nullptr,variable);
#endif
    for (std::size_t i = first; i < state_.size(); ++i) {
        const auto& cell = cells_[i];
        end_[i] = (state_[i] + trial_[i] + pipeRhs(w_[i], cell, flux_[i], flux_[i + 1], variable) * dt) * 0.5;
        if (cell.heat != 0) wallHeat_ += cell.heat * (cell.wallTemperature - w_[i].temperature(variable)) / cell.inverseVolume;
        const bool admissible = physical(end_[i]);
        valid &= admissible;
        if (admissible) {
            w_[i] = primitive(end_[i], variable);
            if (prepareNext)
                stagedWaveRate_ = std::max(stagedWaveRate_, pipeRate(w_[i], cell, dx_, variable));
        }
    }
    wallHeat_ *= 0.5 * dt;
    primitivesStaged_ = valid;
    return valid;
}

void Pipe::commit() {
    state_.swap(end_);
    waveRate_ = stagedWaveRate_;
    primitivesCurrent_ = primitivesStaged_;
    primitivesStaged_ = false;
}

void Pipe::advance(double dt) {
    if (!(dt > 0 && std::isfinite(dt))) throw std::invalid_argument("invalid pipe timestep");
    double elapsed = 0;
    while (elapsed < dt) {
        double step = std::min(dt - elapsed, stableStep());
        for (int attempts = 0; !stage(step, true, StepLimit::prepareNext); ++attempts) {
            if (stage(step, false, StepLimit::prepareNext)) { ++firstOrderSteps; break; }
            if (attempts == 14) throw std::runtime_error("pipe positivity retries exhausted");
            ++rejectedSteps;
            step *= 0.5;
        }
        commit();
        elapsed += step;
    }
}

} // namespace kinetra
