#include "kinetra/engine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace kinetra {
namespace {

using Clock = std::chrono::steady_clock;
constexpr Primitive ambient{atmosphere / (gasR * roomTemperature), 0, atmosphere, 1};
constexpr double rpmScale = 60.0 / (2 * pi);
constexpr double fuelEnergy = 43.0e6;
constexpr double seatLift = 0.00015;

double area(double diameter) { return pi * diameter * diameter * 0.25; }

double elapsed(Clock::time_point start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

double wiebe(double fraction) {
    const double x = std::clamp(fraction, 0.0, 1.0);
    return -std::expm1(-5 * x * x * x) / 0.9932620530009145;
}

double draw(std::uint32_t& seed) {
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return static_cast<double>(seed) / 4294967296.0;
}

Gas restriction(Primitive a, Primitive b, double throat, double lineArea,
                 Primitive inside, bool pipeOnRight) {
    const double flow = orifice(a, b, throat) / lineArea;
    const auto source = flow >= 0 ? a : b;
    const double enthalpy = cpGas * source.temperature() + 0.5 * source.u * source.u;
    const bool intoPipe = (pipeOnRight && flow >= 0) || (!pipeOnRight && flow < 0);
    const double speed = intoPipe ? std::abs(flow) / source.rho : std::abs(inside.u);
    const Primitive reflected{inside.rho, -inside.u, inside.p, inside.freshFraction};
    const double wallPressure = pipeOnRight ? hllc(reflected, inside).momentum : hllc(inside, reflected).momentum;
    const double opening = std::min(throat / lineArea, 1.0);
    const double pressure = wallPressure * (1 - opening) + inside.p * opening;
    return {flow, pressure + std::abs(flow) * speed, flow * enthalpy, flow * source.freshFraction};
}

} // namespace

Engine::Engine(EngineConfig cfg) : config_(std::move(cfg)) {
    config_.validate();
    layout_ = geometry(config_);
    cylinders_.resize(layout_.size());
    nextCylinders_.resize(layout_.size());
    runners_.resize(layout_.size());
    plenum_ = {conservative(ambient) * config_.plenumVolume, config_.plenumVolume};
    const Primitive exhaustInitial{atmosphere / (gasR * roomTemperature), 0, atmosphere, 0};
    for (auto& tank : collectors_) tank = {conservative(exhaustInitial) * config_.collectorVolume, config_.collectorVolume};
    airbox_ = addPipe(PipeRole::airbox, 0, config_.airboxLength + 0.61 * config_.airboxDiameter / 2,
                      config_.airboxDiameter, ambient);
    auto& airbox = pipes_[airbox_];
    airbox.left.type = BoundaryType::pressureRelease;
    const std::vector<double> inlet(airbox.size() + 1, airbox.area(0));
    std::vector<double> filter(airbox.size());
    filter[airbox.size() / 4] = config_.airFilterLoss;
    airbox.setGeometry(inlet, 0.015, 8, roomTemperature, filter);

    for (std::size_t i = 0; i < cylinders_.size(); ++i) {
        auto& cylinder = cylinders_[i];
        cylinder.volume = slider(config_, -layout_[i].phase).volume;
        cylinder.gas = conservative(ambient) * cylinder.volume;
        cylinder.randomState = 0xb5297a4du * static_cast<std::uint32_t>(i + 1);
        runners_[i][0] = addPipe(PipeRole::intake, static_cast<int>(i), config_.intakeRunner, config_.intakeDiameter, ambient);
        const int exhaust = runners_[i][1] = addPipe(PipeRole::exhaust, static_cast<int>(i), config_.exhaustRunner, config_.exhaustDiameter, exhaustInitial);
        auto& runner = pipes_[exhaust];
        const std::vector<double> faces(runner.size() + 1, runner.area(0));
        runner.setGeometry(faces, config_.exhaustFriction, config_.exhaustHeatTransfer, config_.wallTemperature + 70);
        const int bank = layout_[i].bank;
        if (tails_[bank] >= 0) continue;
        const double tailLength = config_.tailLength + 0.61 * config_.tailDiameter / 2;
        tails_[bank] = addPipe(PipeRole::tailpipe, bank, tailLength, config_.tailDiameter, exhaustInitial);
        auto& tail = pipes_[tails_[bank]];
        tail.right.type = BoundaryType::pressureRelease;
        std::vector<double> tailFaces(tail.size() + 1, area(config_.tailDiameter));
        std::vector<double> losses(tail.size());
        losses[tail.size() / 6] = config_.catalyticLoss;
        for (int j = 1; j < tail.size(); ++j) {
            const double x = ((j * tail.dx()) - tailLength * 0.67) * 2;
            if (std::abs(x) < config_.mufflerLength)
                tailFaces[j] += (area(config_.mufflerDiameter) - area(config_.tailDiameter))
                              * (0.5 + 0.5 * std::cos(pi * x / config_.mufflerLength));
        }
        tail.setGeometry(tailFaces, config_.exhaustFriction, config_.exhaustHeatTransfer, config_.wallTemperature, losses);
        resonators_[bank] = addPipe(PipeRole::resonator, bank, config_.resonatorLength, config_.resonatorDiameter, exhaustInitial);
    }
}

int Engine::addPipe(PipeRole role, int number, double length, double diameter, Primitive initial) {
    const auto index = static_cast<int>(pipes_.size());
    pipes_.emplace_back(length, std::max(4, static_cast<int>(std::ceil(length / config_.dx))), area(diameter), initial);
    locations_.push_back({role, number});
    return index;
}

double Engine::step(const Control& control, double maxStep) {
    if (!(maxStep > 0) || !std::isfinite(maxStep) || !std::isfinite(control.brake) || !std::isfinite(control.throttle))
        throw std::invalid_argument("invalid engine controls or timestep");
    const auto start = detailedProfiling_ ? Clock::now() : Clock::time_point{};
    double dt = maxStep;
    for (const auto& pipe : pipes_) dt = std::min(dt, pipe.stableStep());
    if (control.fixedStep) {
        if (!(*control.fixedStep > 0 && *control.fixedStep <= dt * (1 + 1e-12)))
            throw std::runtime_error("requested fixed engine timestep exceeds CFL limit");
        dt = *control.fixedStep;
    }
    if (detailedProfiling_) profile_.stableSeconds += elapsed(start);
    for (unsigned attempt = 0; attempt < 15; ++attempt) {
        if (stage(control, dt, true)) { commit(); return dt; }
        if (stage(control, dt, false)) { ++profile_.firstOrder; commit(); return dt; }
        if (control.fixedStep) throw std::runtime_error("fixed step failed positivity check");
        ++profile_.retries;
        dt *= 0.5;
    }
    throw std::runtime_error("engine coupling could not produce an admissible step");
}

bool Engine::stage(const Control& control, double dt, bool linear) {
    const auto start = detailedProfiling_ ? Clock::now() : Clock::time_point{};
    nextState_ = state_;
    nextBalance_ = balance_;
    nextPlenum_ = plenum_;
    nextCollectors_ = collectors_;
    nextCylinders_ = cylinders_;
    const double rpm = state_.rpm();
    const double demand = std::clamp(control.throttle, 0.0, 1.0);
    const bool cranking = control.starter && rpm < config_.starterRpm;
    const double starter = cranking ? config_.starterTorque * (1 - rpm / config_.starterRpm) : 0;
    const double brake = std::max(0.0, control.brake) * std::min(rpm / 60.0, 1.0);
    const double friction = config_.baseFriction * std::min(rpm / 80.0, 1.0) + config_.viscousFriction * state_.omega;
    const double inertia = config_.inertia + config_.flywheel;
    const double predictedTorque = state_.indicatedTorque + starter - brake - friction;
    const double delta = std::max(0.0, (state_.omega + predictedTorque * dt / (2 * inertia)) * dt);
    const double error = (config_.idleRpm - rpm) / config_.idleRpm;
    if (control.ignition && demand < 0.08 && rpm > 350 && rpm < 1.45 * config_.idleRpm)
        nextIdleIntegral_ = std::clamp(idleIntegral_ + dt * 0.012 * error, -0.0025, 0.022);
    else
        nextIdleIntegral_ = idleIntegral_ * (1 - dt);
    const double idle = control.ignition ? std::clamp(0.0040 + nextIdleIntegral_ + 0.021 * error, 0.0018, 0.026) : 0.0007;
    const double commanded = std::max(demand, idle);
    nextState_.throttle += (commanded - state_.throttle) * (dt / (0.025 + dt));
    nextState_.limiter = rpm > config_.limitRpm || (state_.limiter && rpm > config_.limitRpm - 180);
    const auto fuelEnabled = control.ignition && !nextState_.limiter && rpm > 110;

    auto& airbox = pipes_[airbox_];
    const auto inlet = airbox.at(airbox.size() - 1);
    const auto plenum = plenum_.state();
    airbox.right = {BoundaryType::prescribed, {}, restriction(inlet, plenum,
                    0.82 * area(config_.throttleDiameter) * nextState_.throttle,
                    airbox.area(airbox.size()), inlet, false)};

    for (std::size_t i = 0; i < cylinders_.size(); ++i) {
        auto& cyl = nextCylinders_[i];
        const double phase = wrap(state_.angle - layout_[i].phase, cycle);
        const double middle = phase + 0.5 * delta;
        cyl.intakeLift = valveLift(config_.intake, middle);
        cyl.exhaustLift = valveLift(config_.exhaust, middle);
        auto& intake = pipes_[runners_[i][0]];
        auto& exhaust = pipes_[runners_[i][1]];
        intake.left = {BoundaryType::ambient, plenum};
        exhaust.right = {BoundaryType::ambient, collectors_[layout_[i].bank].state()};
        const auto cylinder = cyl.state();
        const auto inletEnd = intake.at(intake.size() - 1);
        const auto exhaustEnd = exhaust.at(0);
        intake.right = {BoundaryType::prescribed, {}, restriction(inletEnd, cylinder,
                    0.72 * valveArea(config_.intake, cyl.intakeLift), intake.area(intake.size()), inletEnd, false)};
        exhaust.left = {BoundaryType::prescribed, {}, restriction(cylinder, exhaustEnd,
                    0.73 * valveArea(config_.exhaust, cyl.exhaustLift), exhaust.area(0), exhaustEnd, true)};
    }
    for (int bank = 0; bank < 2; ++bank) {
        if (tails_[bank] < 0) continue;
        pipes_[tails_[bank]].left = {BoundaryType::ambient, collectors_[bank].state()};
        pipes_[resonators_[bank]].left = {BoundaryType::ambient, collectors_[bank].state()};
    }
    if (detailedProfiling_) profile_.couplingSeconds += elapsed(start);
    const auto pipeStart = detailedProfiling_ ? Clock::now() : Clock::time_point{};
    for (auto& pipe : pipes_) {
        if (!pipe.stage(dt, linear)) return false;
        nextBalance_.ductHeat += pipe.wallHeat();
    }
    if (detailedProfiling_) profile_.pipeSeconds += elapsed(pipeStart);
    const auto thermoStart = detailedProfiling_ ? Clock::now() : Clock::time_point{};

    const auto throughThrottle = airbox.fluxRight() * (dt * airbox.area(airbox.size()));
    nextPlenum_.gas += throughThrottle;
    nextBalance_.ambient += airbox.fluxLeft() * (dt * airbox.area(0));
    nextState_.intakeFlow = -airbox.fluxLeft().mass * airbox.area(0) / ambient.rho;
    nextState_.intakeVelocity = nextState_.intakeFlow / airbox.area(0);
    nextState_.indicatedTorque = 0;
    nextState_.mechanicalForce = 0;
    nextState_.valveSeatVelocity = 0;

    for (std::size_t i = 0; i < cylinders_.size(); ++i) {
        auto& cyl = nextCylinders_[i];
        const auto& intake = pipes_[runners_[i][0]];
        const auto& exhaust = pipes_[runners_[i][1]];
        nextPlenum_.gas += intake.fluxLeft() * (-dt * intake.area(0));
        nextCollectors_[layout_[i].bank].gas += exhaust.fluxRight() * (dt * exhaust.area(exhaust.size()));
        auto incoming = intake.fluxRight() * (dt * intake.area(intake.size()));
        auto outgoing = exhaust.fluxLeft() * (dt * exhaust.area(0));
        const double lost = std::max(0.0, -incoming.mass) + std::max(0.0, outgoing.mass);
        if (lost >= cyl.gas.mass) return false;
        cyl.fuel *= 1 - lost / cyl.gas.mass;
        cyl.gas += incoming - outgoing;
        cyl.gas.momentum = 0;
        if (!physical(cyl.gas)) return false;

        const double phase = wrap(state_.angle - layout_[i].phase, cycle);
        const auto position = slider(config_, phase + delta);
        const double beforeWork = cyl.gas.energy;
        cyl.gas.energy *= std::pow(cyl.volume / position.volume, gammaGas - 1);
        const double work = beforeWork - cyl.gas.energy;
        nextBalance_.cylinderWork += work;
        const double deltaVolume = position.volume - cyl.volume;
        cyl.volume = position.volume;
        cyl.pressureTorque = delta > 1e-9 ? (work - atmosphere * deltaVolume) / delta
                                         : (cyl.state().p - atmosphere) * position.volumeDerivative;
        nextState_.indicatedTorque += cyl.pressureTorque;

        const double sinceIgnition = wrap(phase + config_.ignitionAdvance * degrees, cycle);
        const bool spark = sinceIgnition + delta >= cycle;
        if (spark) {
            cyl.burnProgress = 0;
            cyl.burnFuel = 0;
            if (fuelEnabled) {
                constexpr double stoichiometric = 14.7;
                const double amount = cyl.gas.fresh / config_.airFuelRatio;
                const double sensible = amount * cvGas * roomTemperature;
                cyl.gas.mass += amount;
                cyl.gas.energy += sensible;
                cyl.fuel += amount;
                cyl.burnFuel = std::min(cyl.fuel, cyl.gas.fresh / stoichiometric);
                cyl.burnScale = 0.97 + 0.06 * draw(cyl.randomState);
                nextState_.fuelUsed += amount;
                nextBalance_.fuel += amount;
                nextBalance_.fuelSensible += sensible;
            }
        }
        if (cyl.burnFuel > 0 && cyl.burnProgress < 1) {
            const double angle = spark ? sinceIgnition + delta - cycle : sinceIgnition + delta;
            const double progress = wiebe(angle / (config_.burnDegrees * degrees * cyl.burnScale));
            const double reacted = std::min({(progress - cyl.burnProgress) * cyl.burnFuel,
                                             cyl.fuel, cyl.gas.fresh / 14.7});
            if (reacted > 0) {
                cyl.gas.fresh -= 14.7 * reacted;
                cyl.fuel -= reacted;
                const double released = config_.efficiency * fuelEnergy * reacted;
                cyl.gas.energy += released;
                nextBalance_.combustion += released;
            }
            cyl.burnProgress = progress;
        }
        const auto thermodynamic = cyl.state();
        const double surface = 2 * config_.pistonArea() + 4 * cyl.volume / config_.bore;
        const double heat = config_.heatTransfer * surface * (config_.wallTemperature - thermodynamic.temperature()) * dt;
        cyl.gas.energy += heat;
        nextBalance_.cylinderHeat += heat;
        if (!physical(cyl.gas)) return false;
        nextState_.mechanicalForce += (thermodynamic.p - atmosphere) * config_.pistonArea();
        const auto& prior = cylinders_[i];
        if (cyl.intakeLift < seatLift && prior.intakeLift >= seatLift)
            nextState_.valveSeatVelocity += (prior.intakeLift - cyl.intakeLift) / dt;
        if (cyl.exhaustLift < seatLift && prior.exhaustLift >= seatLift)
            nextState_.valveSeatVelocity += (prior.exhaustLift - cyl.exhaustLift) / dt;
    }

    nextState_.exhaustPressure = 0;
    nextState_.exhaustTemperature = 0;
    int activeBanks = 0;
    for (int bank = 0; bank < 2; ++bank) {
        if (tails_[bank] < 0) continue;
        ++activeBanks;
        const auto& tail = pipes_[tails_[bank]];
        const auto& resonator = pipes_[resonators_[bank]];
        auto& tank = nextCollectors_[bank];
        tank.gas += tail.fluxLeft() * (-dt * tail.area(0)) + resonator.fluxLeft() * (-dt * resonator.area(0));
        tank.gas.momentum = 0;
        if (!physical(tank.gas)) return false;
        const double exitArea = tail.area(tail.size());
        nextBalance_.ambient += tail.fluxRight() * (-dt * exitArea);
        const auto exit = tail.at(tail.size() - 1);
        nextState_.exhaustFlow[bank] = tail.fluxRight().mass * exitArea / exit.rho;
        nextState_.exhaustVelocity[bank] = nextState_.exhaustFlow[bank] / exitArea;
        nextState_.exhaustPressure += tank.state().p;
        nextState_.exhaustTemperature += tank.state().temperature();
    }
    nextState_.exhaustPressure /= activeBanks;
    nextState_.exhaustTemperature /= activeBanks;
    nextPlenum_.gas.momentum = 0;
    if (!physical(nextPlenum_.gas)) return false;
    nextState_.intakePressure = nextPlenum_.state().p;
    nextState_.frictionTorque = friction;
    nextState_.shaftTorque = nextState_.indicatedTorque - friction;
    nextState_.brakeTorque = brake;
    nextState_.omega = std::max(0.0, state_.omega + (nextState_.shaftTorque + starter - brake) * dt / inertia);
    nextState_.power = nextState_.shaftTorque * nextState_.omega;
    nextState_.angle = wrap(state_.angle + delta, cycle);
    nextState_.time += dt;
    if (detailedProfiling_) profile_.cylinderSeconds += elapsed(thermoStart);
    return true;
}

void Engine::commit() {
    for (auto& pipe : pipes_) pipe.commit();
    std::swap(cylinders_, nextCylinders_);
    plenum_ = nextPlenum_;
    collectors_ = nextCollectors_;
    state_ = nextState_;
    balance_ = nextBalance_;
    idleIntegral_ = nextIdleIntegral_;
    ++profile_.steps;
}

Gas Engine::inventory() const {
    auto total = plenum_.gas;
    for (int bank = 0; bank < 2; ++bank) {
        if (tails_[bank] >= 0) total += collectors_[bank].gas;
    }
    for (const auto& cylinder : cylinders_) total += cylinder.gas;
    for (const auto& pipe : pipes_) total += pipe.integral();
    return total;
}

std::size_t Engine::cellCount() const {
    std::size_t count{};
    for (const auto& pipe : pipes_) count += static_cast<std::size_t>(pipe.size());
    return count;
}

} // namespace kinetra
