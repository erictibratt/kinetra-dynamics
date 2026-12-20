#include "kinetra/engine.hpp"
#ifdef KINETRA_HAS_CUDA
#include "kinetra/cuda_backend.hpp"
#endif

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <thread>
#include <utility>
#if defined(_M_X64) || defined(__x86_64__)
#include <immintrin.h>
#endif
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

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

#ifdef _WIN32
struct CpuTopology {
    std::uintptr_t performanceMask{};
    unsigned performanceLogical{};
};

CpuTopology cpuTopology() {
    DWORD length = 0;
    GetLogicalProcessorInformationEx(RelationProcessorCore, nullptr, &length);
    if (length == 0) return {};
    std::vector<unsigned char> buffer(length);
    auto* info = reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX>(buffer.data());
    if (!GetLogicalProcessorInformationEx(RelationProcessorCore, info, &length)) return {};
    unsigned highest = 0, lowest = ~0u;
    for (DWORD offset = 0; offset < length;) {
        const auto* entry = reinterpret_cast<const SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(buffer.data() + offset);
        if (entry->Size == 0) return {};
        if (entry->Relationship == RelationProcessorCore) {
            highest = std::max<unsigned>(highest, entry->Processor.EfficiencyClass);
            lowest = std::min<unsigned>(lowest, entry->Processor.EfficiencyClass);
        }
        offset += entry->Size;
    }
    if (lowest == highest) return {}; // homogeneous CPU: let the scheduler place threads
    DWORD_PTR process = 0, system = 0;
    if (!GetProcessAffinityMask(GetCurrentProcess(), &process, &system)) return {};
    CpuTopology result;
    for (DWORD offset = 0; offset < length;) {
        const auto* entry = reinterpret_cast<const SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(buffer.data() + offset);
        if (entry->Relationship == RelationProcessorCore && entry->Processor.EfficiencyClass == highest &&
            entry->Processor.GroupCount == 1 && entry->Processor.GroupMask[0].Group == 0) {
            const auto bits = static_cast<std::uintptr_t>(entry->Processor.GroupMask[0].Mask)
                            & static_cast<std::uintptr_t>(process);
            result.performanceMask |= bits;
            result.performanceLogical += static_cast<unsigned>(std::popcount(bits));
        }
        offset += entry->Size;
    }
    return result;
}

void pinCurrentThread(std::uintptr_t mask) {
    if (mask) SetThreadAffinityMask(GetCurrentThread(), static_cast<DWORD_PTR>(mask));
}
#endif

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

template<bool variable> Primitive stagnation(Primitive pipeState) {
    if constexpr (variable) {
        const auto gas=caloricGas(pipeState.freshFraction);
        const double temperature=pipeState.p/(pipeState.rho*gas.r);
        const double totalH=gas.energy(temperature)+gas.r*temperature+0.5*pipeState.u*pipeState.u;
        const double totalT=gas.temperature(totalH,true);
        const double cp=gas.cv(0.5*(temperature+totalT))+gas.r;
        const double totalP=pipeState.p*std::pow(totalT/temperature,cp/gas.r);
        return {totalP/(gas.r*totalT),0,totalP,pipeState.freshFraction};
    } else {
        const double ratio=1+(gammaGas-1)*0.5*pipeState.u*pipeState.u*pipeState.rho/(gammaGas*pipeState.p);
        const double pressure=pipeState.p*ratio*ratio*ratio*std::sqrt(ratio);
        return {pressure/(gasR*pipeState.temperature()*ratio),0,pressure,pipeState.freshFraction};
    }
}

template<bool variable>
Gas restriction(Primitive a, Primitive b, double throat, double lineArea,
                 Primitive inside, bool pipeOnRight) {
    const double wallPressure = reflectedWallPressure(inside, pipeOnRight, variable);
    if(throat<=0) return {0,wallPressure,0,0};
    const Primitive upstreamA=!pipeOnRight&&a.u>0?stagnation<variable>(a):a;
    const Primitive upstreamB=pipeOnRight&&b.u<0?stagnation<variable>(b):b;
    const double flow = orifice(upstreamA,upstreamB,throat,variable)/lineArea;
    const auto source = flow >= 0 ? upstreamA : upstreamB;
    double sensible;
    if constexpr (variable) {
        const auto gas=caloricGas(source.freshFraction);
        sensible=gas.energy(source.p/(source.rho*gas.r))+source.p/source.rho;
    } else {
        sensible=cpGas*source.temperature();
    }
    const double enthalpy = sensible + 0.5 * source.u * source.u;
    const bool intoPipe = (pipeOnRight && flow >= 0) || (!pipeOnRight && flow < 0);
    const double speed = intoPipe ? std::abs(flow) / source.rho : std::abs(inside.u);
    const double opening = std::min(throat / lineArea, 1.0);
    const double pressure = wallPressure * (1 - opening) + inside.p * opening;
    return {flow, pressure + std::abs(flow) * speed, flow * enthalpy, flow * source.freshFraction};
}

} // namespace

class Engine::Dispatch {
public:
    Dispatch(std::vector<Pipe>& pipes,unsigned count,std::uintptr_t requestedAffinity=0) : pipes_(pipes), groups_(count) {
        std::vector<std::size_t> order(pipes.size());
        std::iota(order.begin(),order.end(),std::size_t{});
        std::sort(order.begin(),order.end(),[&](auto a,auto b){return pipes[a].size()>pipes[b].size();});
        std::vector<int> work(count);
        for(const auto pipe:order) {
            const auto group=static_cast<std::size_t>(std::min_element(work.begin(),work.end())-work.begin());
            groups_[group].indices.push_back(pipe);
            // Include a small fixed-cost allowance per pipe so balanced groups
            // account for stage/dispatch overhead on short runners.
            work[group]+=pipes[pipe].size()+8;
        }
#ifdef _WIN32
        affinity_ = requestedAffinity ? requestedAffinity : cpuTopology().performanceMask;
        workerPriority_ = GetThreadPriority(GetCurrentThread());
        if (affinity_) {
            const auto previous = SetThreadAffinityMask(GetCurrentThread(), static_cast<DWORD_PTR>(affinity_));
            if (previous) previousAffinity_ = static_cast<std::uintptr_t>(previous);
        }
#else
        (void)count;
        (void)requestedAffinity;
#endif
        try {
            for(unsigned i=1;i<count;++i) workers_.emplace_back([this,i]{
#ifdef _WIN32
                pinCurrentThread(affinity_);
                if (workerPriority_ != THREAD_PRIORITY_ERROR_RETURN)
                    SetThreadPriority(GetCurrentThread(), workerPriority_);
#endif
                run(i);
            });
        } catch(...) {
            stop();
#ifdef _WIN32
            if (previousAffinity_) SetThreadAffinityMask(GetCurrentThread(), static_cast<DWORD_PTR>(previousAffinity_));
#endif
            throw;
        }
    }

    ~Dispatch() {
        stop();
#ifdef _WIN32
        if (previousAffinity_) SetThreadAffinityMask(GetCurrentThread(), static_cast<DWORD_PTR>(previousAffinity_));
#endif
    }

    [[nodiscard]] bool stage(double dt,bool linear,std::uint64_t& assists) {
        dt_=dt;
        linear_=linear;
        const auto token=generation_.fetch_add(1)+1;
        if(sleeping_.load()>0) generation_.notify_all();
        bool valid=work(groups_.front());
        // A worker can be asleep or descheduled when this stage is published.
        // Claim any remaining groups on the caller before waiting on running work.
        for(unsigned i=1;i<groups_.size();++i)
            if(process(groups_[i],token)) ++assists;
        for(unsigned i=1;i<groups_.size();++i) {
            auto& g=groups_[i];
            unsigned spins=0;
            auto done=g.done.load(std::memory_order_acquire);
            while(done!=token) {
                if(++spins<4800) {
                    pause();
                } else {
                    g.waiting.store(true);
                    if(g.done.load()==done) g.done.wait(done,std::memory_order_relaxed);
                    g.waiting.store(false);
                }
                done=g.done.load(std::memory_order_acquire);
            }
            valid &= g.valid;
        }
        return valid;
    }

private:
    struct alignas(64) Group {
        std::vector<std::size_t> indices;
        std::atomic<std::uint64_t> claimed{};
        std::atomic<std::uint64_t> done{};
        std::atomic<bool> waiting{};
        bool valid{};
    };

    static void pause() {
#if defined(_M_X64) || defined(__x86_64__)
        _mm_pause();
#else
        std::this_thread::yield();
#endif
    }

    bool work(const Group& group) {
        for(const auto i:group.indices) if(!pipes_[i].stage(dt_,linear_,StepLimit::prepareNext)) return false;
        return true;
    }

    bool process(Group& group,std::uint64_t token) {
        auto expected=token-1;
        if(group.claimed.load(std::memory_order_relaxed)!=expected ||
           !group.claimed.compare_exchange_strong(expected,token,std::memory_order_relaxed)) return false;
        group.valid=work(group);
        group.done.store(token);
        if(group.waiting.load()) group.done.notify_one();
        return true;
    }

    void run(unsigned index) {
        std::uint64_t seen=0;
        auto& group=groups_[index];
        for(;;) {
            auto token=generation_.load(std::memory_order_acquire);
            unsigned spins=0;
            while(token==seen) {
                if(++spins<4800) {
                    pause();
                } else {
                    sleeping_.fetch_add(1);
                    if(generation_.load()==seen) generation_.wait(seen,std::memory_order_relaxed);
                    sleeping_.fetch_sub(1);
                }
                token=generation_.load(std::memory_order_acquire);
            }
            if(stopping_.load(std::memory_order_acquire)) return;
            process(group,token);
            seen=token;
        }
    }

    void stop() {
        stopping_.store(true,std::memory_order_release);
        generation_.fetch_add(1,std::memory_order_release);
        generation_.notify_all();
        for(auto& thread:workers_) if(thread.joinable()) thread.join();
    }

    std::vector<Pipe>& pipes_;
    std::vector<Group> groups_;
    std::vector<std::thread> workers_;
    std::atomic<bool> stopping_{};
    std::atomic<unsigned> sleeping_{};
    alignas(64) std::atomic<std::uint64_t> generation_{};
#ifdef _WIN32
    std::uintptr_t affinity_{};
    std::uintptr_t previousAffinity_{};
    int workerPriority_{THREAD_PRIORITY_NORMAL};
#endif
    double dt_{};
    bool linear_{};
};

Engine::Engine(EngineConfig cfg) : config_(std::move(cfg)) {
    config_.validate();
    const bool variable = config_.gasModel == 1;
    layout_ = geometry(config_);
    {
        const double diameterRatio = EngineConfig::referenceThrottleDiameter/config_.throttleDiameter;
        idleThrottleScale_ = diameterRatio*diameterRatio/config_.intakeBranches();
    }
    cylinders_.resize(layout_.size());
    nextCylinders_.resize(layout_.size());
    runners_.resize(layout_.size());
    state_.cylinderCount = static_cast<int>(layout_.size());
    state_.exhaustRunnerLength = config_.exhaustRunner;
    state_.exhaustTailLength = config_.tailLength;
    state_.engineFlagsValid = true;
    state_.exhaustOutletRadius = 0.5 * config_.tailDiameter;
    for (std::size_t i = 0; i < layout_.size(); ++i) state_.cylinderBank[i] = layout_[i].bank;
    const double plenumVolume = config_.plenumVolume / config_.intakePlenums();
    for (int i=0; i<config_.intakePlenums(); ++i)
        plenums_[i] = {conservative(ambient,variable)*plenumVolume,plenumVolume};
    const double exhaustR = variable ? caloricGas(0).r : gasR;
    const Primitive exhaustInitial{atmosphere / (exhaustR * roomTemperature), 0, atmosphere, 0};
    for (auto& tank : collectors_)
        tank = {conservative(exhaustInitial, variable) * config_.collectorVolume, config_.collectorVolume};
    for (int i=0; i<config_.intakeBranches(); ++i) {
        airboxes_[i] = addPipe(PipeRole::airbox,i,config_.airboxLength,config_.airboxDiameter,ambient);
        auto& airbox = pipes_[airboxes_[i]];
        airbox.left.type = BoundaryType::radiation;
        const std::vector<double> inlet(airbox.size()+1,airbox.area(0));
        std::vector<double> filter(airbox.size());
        filter[airbox.size()/4] = config_.airFilterLoss;
        airbox.setGeometry(inlet,0.015,8,roomTemperature,filter);
    }

    for (std::size_t i = 0; i < cylinders_.size(); ++i) {
        auto& cylinder = cylinders_[i];
        cylinder.volume = slider(config_, -layout_[i].phase).volume;
        cylinder.gas = conservative(ambient, variable) * cylinder.volume;
        cylinder.variableGas = variable;
        cylinder.randomState = 0xb5297a4du * static_cast<std::uint32_t>(i + 1);
        runners_[i][0] = addPipe(PipeRole::intake, static_cast<int>(i), config_.intakeRunner, config_.intakeDiameter, ambient);
        const int exhaust = runners_[i][1] = addPipe(PipeRole::exhaust, static_cast<int>(i), config_.exhaustRunner, config_.exhaustDiameter, exhaustInitial);
        auto& runner = pipes_[exhaust];
        const std::vector<double> faces(runner.size() + 1, runner.area(0));
        runner.setGeometry(faces, config_.exhaustFriction, config_.exhaustHeatTransfer, config_.wallTemperature + 70);
        const int bank = layout_[i].bank;
        if (tails_[bank] >= 0) continue;
        const double tailLength = config_.tailLength;
        tails_[bank] = addPipe(PipeRole::tailpipe, bank, tailLength, config_.tailDiameter, exhaustInitial);
        auto& tail = pipes_[tails_[bank]];
        tail.right.type = BoundaryType::radiation;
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
        auto& resonator = pipes_[resonators_[bank]];
        const std::vector<double> resonatorFaces(resonator.size() + 1, area(config_.resonatorDiameter));
        resonator.setGeometry(resonatorFaces, config_.exhaustFriction, config_.exhaustHeatTransfer, config_.wallTemperature);
    }
    if(config_.crossover==1) {
        crossover_[0]=addPipe(PipeRole::crossover,0,config_.crossoverLength,config_.crossoverDiameter,exhaustInitial);
        auto& duct = pipes_[crossover_[0]];
        const std::vector<double> ductFaces(duct.size()+1, area(config_.crossoverDiameter));
        duct.setGeometry(ductFaces, config_.exhaustFriction, config_.exhaustHeatTransfer, config_.wallTemperature);
    } else if(config_.crossover==2) {
        const double half=0.5*config_.crossoverLength;
        const double volume=area(config_.crossoverDiameter)*0.065;
        merge_={conservative(exhaustInitial,variable)*volume,volume};
        for(int bank=0;bank<2;++bank) {
            crossover_[bank]=addPipe(PipeRole::crossover,bank,half,config_.crossoverDiameter,exhaustInitial);
            auto& duct = pipes_[crossover_[bank]];
            const std::vector<double> ductFaces(duct.size()+1, area(config_.crossoverDiameter));
            duct.setGeometry(ductFaces, config_.exhaustFriction, config_.exhaustHeatTransfer, config_.wallTemperature);
        }
    }
}

Engine::~Engine() = default;

void Engine::setThreadCount(unsigned count, std::uintptr_t affinityMask) {
    if(count==0||count>12) throw std::invalid_argument("CFD worker count must be between 1 and 12");
    dispatch_.reset();
    if(count>1) dispatch_=std::make_unique<Dispatch>(pipes_,std::min(count,static_cast<unsigned>(pipes_.size())),affinityMask);
}

unsigned defaultWorkerCount() {
    unsigned available = std::thread::hardware_concurrency();
#ifdef _WIN32
    if (const auto topology = cpuTopology(); topology.performanceLogical > 0)
        available = topology.performanceLogical;
#endif
    if (available == 0) return 1;
    const unsigned capped = std::min(12u, available);
    return capped > 2 ? capped - 2 : std::max(1u, capped - 1);
}

bool Engine::usingCuda() const {
#ifdef KINETRA_HAS_CUDA
    return static_cast<bool>(device_);
#else
    return false;
#endif
}

void Engine::setCuda(bool enabled) {
#ifdef KINETRA_HAS_CUDA
    if(enabled&&!device_) device_=std::make_unique<CudaNetwork>(pipes_);
    if(!enabled&&device_) {
        refreshFields();
        device_.reset();
    }
#else
    if(enabled) throw std::runtime_error("CUDA support was disabled at build time");
#endif
}

void Engine::refreshFields() {
#ifdef KINETRA_HAS_CUDA
    if(device_) device_->download(pipes_);
#endif
}

Primitive Engine::port(int pipe,bool left) const {
#ifdef KINETRA_HAS_CUDA
    if(device_) {
        const auto& report=device_->report(static_cast<std::size_t>(pipe));
        return left?report.left:report.right;
    }
#endif
    const auto& tube=pipes_[pipe];
    return tube.at(left?0:tube.size()-1);
}

Primitive Engine::stagedPort(int pipe,bool left) const {
#ifdef KINETRA_HAS_CUDA
    if(device_) {
        const auto& report=device_->stagedReport(static_cast<std::size_t>(pipe));
        return left?report.left:report.right;
    }
#endif
    const auto& tube=pipes_[pipe];
    return tube.stagedAt(left?0:tube.size()-1);
}

Gas Engine::flux(int pipe,bool left) const {
#ifdef KINETRA_HAS_CUDA
    if(device_) {
        const auto& report=device_->stagedReport(static_cast<std::size_t>(pipe));
        return left?report.leftFlux:report.rightFlux;
    }
#endif
    const auto& tube=pipes_[pipe];
    return left?tube.fluxLeft():tube.fluxRight();
}

Primitive Engine::pipeProbe(int pipe,double cellFraction) const {
    const auto& tube=pipes_.at(static_cast<std::size_t>(pipe));
    if(cellFraction<=0) return port(pipe,true);
    if(cellFraction>=1) return port(pipe,false);
    return tube.at(static_cast<int>((tube.size()-1)*cellFraction));
}

ExhaustPathProbe Engine::exhaustPathProbe() const {
    const auto acceptedMassFlow = [&](int index, bool left) {
        const auto& pipe = pipes_[index];
        const double faceArea = pipe.area(left ? 0 : pipe.size());
#ifdef KINETRA_HAS_CUDA
        if (device_) {
            const auto& report = device_->report(static_cast<std::size_t>(index));
            return (left ? report.leftFlux.mass : report.rightFlux.mass) * faceArea;
        }
#endif
        return (left ? pipe.fluxLeft().mass : pipe.fluxRight().mass) * faceArea;
    };
    ExhaustPathProbe probe;
    for (std::size_t i = 0; i < runners_.size(); ++i)
        probe.runnerExitMassFlow[i] = acceptedMassFlow(runners_[i][1], false);
    for (int bank = 0; bank < 2; ++bank) {
        if (tails_[bank] < 0) continue;
        probe.collectorPressure[bank] = collectors_[bank].state(config_.gasModel == 1).p;
        probe.tailInletMassFlow[bank] = acceptedMassFlow(tails_[bank], true);
    }
    return probe;
}

int Engine::addPipe(PipeRole role, int number, double length, double diameter, Primitive initial) {
    const auto index = static_cast<int>(pipes_.size());
    pipes_.emplace_back(length, std::max(4, static_cast<int>(std::ceil(length / config_.dx))),
                        area(diameter), initial, config_.gasModel == 1);
    locations_.push_back({role, number});
    return index;
}

double Engine::step(const Control& control, double maxStep) {
    if (!(maxStep > 0) || !std::isfinite(maxStep) || !std::isfinite(control.brake)
        || !std::isfinite(control.throttle) || !std::isfinite(control.drivelineTorque))
        throw std::invalid_argument("invalid engine controls or timestep");
    const auto start = detailedProfiling_ ? Clock::now() : Clock::time_point{};
    double dt = maxStep;
#ifdef KINETRA_HAS_CUDA
    if(device_) {
        for(std::size_t i=0;i<pipes_.size();++i) dt=std::min(dt,device_->report(i).stableStep);
    } else
#endif
    for (const auto& pipe : pipes_) dt = std::min(dt, pipe.stableStep());
    if (control.fixedStep) {
        if (!(*control.fixedStep > 0 && *control.fixedStep <= dt * (1 + 1e-12)))
            throw std::runtime_error("requested fixed engine timestep exceeds CFL limit");
        dt = *control.fixedStep;
    }
    if (detailedProfiling_) profile_.stableSeconds += elapsed(start);
    const bool variable = config_.gasModel == 1;
    for (unsigned attempt = 0; attempt < 15; ++attempt) {
        if (variable ? stage<true>(control, dt, true) : stage<false>(control, dt, true)) { commit(); return dt; }
        if (variable ? stage<true>(control, dt, false) : stage<false>(control, dt, false)) {
            ++profile_.firstOrder;
            commit();
            return dt;
        }
        if (control.fixedStep) throw std::runtime_error("fixed step failed positivity check");
        ++profile_.retries;
        dt *= 0.5;
    }
    throw std::runtime_error("engine coupling could not produce an admissible step");
}

template<bool variable> bool Engine::stage(const Control& control, double dt, bool linear) {
    const auto start = detailedProfiling_ ? Clock::now() : Clock::time_point{};
    nextState_ = state_;
    nextBalance_ = balance_;
    nextPlenums_ = plenums_;
    nextCollectors_ = collectors_;
    nextMerge_=merge_;
    nextCylinders_ = cylinders_;
    const double rpm = state_.rpm();
    const double demand = std::clamp(control.throttle, 0.0, 1.0);
    const bool cranking = control.starter && rpm < config_.starterRpm;
    const double starter = cranking ? config_.starterTorque * (1 - rpm / config_.starterRpm) : 0;
    const double brake = std::max(0.0, control.brake) * std::min(rpm / 60.0, 1.0);
    const double drivelineTorque = control.drivelineTorque;
    const double friction = config_.baseFriction * std::min(rpm / 80.0, 1.0) + config_.viscousFriction * state_.omega;
    const double inertia = config_.inertia + config_.flywheel;
    const double predictedTorque = state_.indicatedTorque + starter - brake - friction + drivelineTorque;
    const double delta = std::max(0.0, (state_.omega + predictedTorque * dt / (2 * inertia)) * dt);
    // The intake throat uses the unoccluded projected area of a butterfly plate.
    // Pedal angle and the idle controller's bypass flow area are separate inputs.
    const double pedalArea=demand<1?1-std::cos(demand*pi*0.5):1;
    double commanded{};
    // Idle air control works in reference-throttle area fraction so every
    // intake layout and throttle diameter receives the same effective bypass
    // area for the same command. The crank-speed measurement is low-pass
    // filtered (cycle-averaged) so combustion torque pulses do not drive the
    // idle air command, and differentiated with a smoothed rate; a lead term
    // anticipates the slow manifold filling when the engine returns from a
    // high-RPM overrun. Conditional integration prevents wind-up while the
    // bypass is saturated (during startup flare or high-RPM overrun).
    constexpr double tauRpm = 0.05;
    constexpr double tauRate = 0.15;
    constexpr double lead = 0.8;
    constexpr double baseIdle = 0.0033;
    constexpr double kpIdle = 0.006;
    constexpr double kiIdle = 0.004;
    constexpr double minIdle = 0.0002;
    constexpr double maxIdle = 0.020;
    const double filterGain = dt / (tauRpm + dt);
    const double previousFilteredRpm = idleRpmFilter_;
    nextIdleRpmFilter_ = idleRpmFilter_ + (rpm - idleRpmFilter_) * filterGain;
    const double filteredRate = (rpm - previousFilteredRpm) / (tauRpm + dt);
    nextIdleRpmRate_ = idleRpmRate_ + (filteredRate - idleRpmRate_) * (dt / (tauRate + dt));
    if (control.ignition && demand < 0.08) {
        const double target = config_.idleRpm * (control.idleGovernor ? 1.08 : 1.0);
        const double predicted = std::clamp(nextIdleRpmFilter_ + lead * nextIdleRpmRate_, 0.0, 2.0 * target);
        const double error = (target - predicted) / target;
        const double raw = baseIdle + idleIntegral_ + kpIdle * error;
        if (!((raw >= maxIdle && error > 0) || (raw <= minIdle && error < 0)))
            nextIdleIntegral_ = std::clamp(idleIntegral_ + kiIdle * error * dt,
                                           minIdle - baseIdle, maxIdle - baseIdle);
        else
            nextIdleIntegral_ = idleIntegral_;
        const double idle = std::clamp(baseIdle + nextIdleIntegral_ + kpIdle * error, minIdle, maxIdle);
        commanded = std::max(pedalArea,idle*idleThrottleScale_);
    } else {
        // The idle trim is held across pedal applications so throttle lift
        // returns to the learned idle airflow without re-learning wind-up.
        nextIdleIntegral_ = idleIntegral_;
        const double idle = 0.0007;
        commanded = std::max(pedalArea,std::min(1.0,idle*idleThrottleScale_));
    }
    nextState_.pedal=demand;
    nextState_.throttle += (commanded - state_.throttle) * (dt / (0.025 + dt));
    nextState_.limiter = rpm > config_.limitRpm || (state_.limiter && rpm > config_.limitRpm - 180);
    const auto fuelEnabled = control.ignition && !nextState_.limiter && rpm > 110;
    nextState_.ignitionOn = control.ignition;
    nextState_.starterActive = cranking;
    nextState_.fuelEnabled = fuelEnabled;
    nextState_.cylinderSpark.fill(false);
    nextState_.cylinderFueling.fill(false);
    nextState_.cylinderBurning.fill(false);
    if (config_.intakeCamRetard != 0 || config_.exhaustCamRetard != 0) {
        const double speed = std::clamp((rpm - config_.camRampStartRpm) /
                         (config_.camRampEndRpm - config_.camRampStartRpm), 0.0, 1.0);
        const double load = std::clamp((demand - config_.camMinPedal) / (1 - config_.camMinPedal), 0.0, 1.0);
        const double command = control.ignition ? speed * speed * (3 - 2 * speed) * load : 0;
        const double gain = dt / (config_.camResponse + dt);
        nextState_.intakeCamOffset += (config_.intakeCamRetard * degrees * command - state_.intakeCamOffset) * gain;
        nextState_.exhaustCamOffset += (config_.exhaustCamRetard * degrees * command - state_.exhaustCamOffset) * gain;
    }
    const double intakeOffset = 0.5 * (state_.intakeCamOffset + nextState_.intakeCamOffset);
    const double exhaustOffset = 0.5 * (state_.exhaustCamOffset + nextState_.exhaustCamOffset);

    double flapLoss = 0;
    if (config_.intakeFlapLoss > 0) {
        const auto ramp = [](double fraction) {
            const double x=std::clamp(fraction,0.0,1.0);
            return x*x*(3-2*x);
        };
        const double open = std::max(ramp(4*rpm/config_.intakeFlapOpenRpm-3),
                                     ramp(3*demand/config_.intakeFlapOpenPedal-2));
        const double target = control.ignition ? 1-open : 0;
        nextState_.intakeFlapClosure += (target-state_.intakeFlapClosure)*dt/(config_.intakeFlapResponse+dt);
        const double closure = 0.5*(state_.intakeFlapClosure+nextState_.intakeFlapClosure);
        flapLoss = config_.intakeFlapLoss*closure*closure;
    }

    const int inletCount = config_.intakeBranches();
    const int plenumCount = config_.intakePlenums();
    std::array<Primitive,2> plenum{};
    for (int i=0; i<plenumCount; ++i) plenum[i] = plenums_[i].state(variable);
    const double throttleArea = 0.82*area(config_.throttleDiameter)*nextState_.throttle;
    for (int i=0; i<inletCount; ++i) {
        const int duct = airboxes_[i];
        auto& airbox = pipes_[duct];
        nextReflection_[i] = reflectedPressure(reflection_[i],port(duct,true),ambient,-1,
                                                config_.airboxDiameter*0.5,dt,variable);
        airbox.left.incomingPressure = 0.5*(reflection_[i]+nextReflection_[i]);
        const auto inlet = port(duct,false);
        airbox.right = {BoundaryType::prescribed,{},restriction<variable>(inlet,plenum[plenumCount==2?i:0],
                         throttleArea,airbox.area(airbox.size()),inlet,false)};
    }

    std::array<Primitive, 2> collectorState{};
    for (int bank = 0; bank < 2; ++bank)
        if (tails_[bank] >= 0) collectorState[bank] = collectors_[bank].state(variable);
    for (std::size_t i = 0; i < cylinders_.size(); ++i) {
        auto& cyl = nextCylinders_[i];
        const double phase = wrap(state_.angle - layout_[i].phase, cycle);
        stagePhase_[i] = phase;
        const double middle = phase + 0.5 * delta;
        cyl.intakeLift = valveLift(config_.intake, middle - intakeOffset);
        cyl.exhaustLift = valveLift(config_.exhaust, middle - exhaustOffset);
        auto& intake = pipes_[runners_[i][0]];
        auto& exhaust = pipes_[runners_[i][1]];
        intake.left = {BoundaryType::ambient, plenum[plenumCount==2?layout_[i].bank:0]};
        exhaust.right = {BoundaryType::ambient, collectorState[layout_[i].bank]};
        const auto inletEnd = port(runners_[i][0],false);
        const auto exhaustEnd = port(runners_[i][1],true);
        const double runnerArea = intake.area(intake.size());
        double valveThroat = config_.intakeDischarge*valveArea(config_.intake,cyl.intakeLift);
        if (flapLoss>0 && valveThroat>0) {
            const double ratio = valveThroat/runnerArea;
            valveThroat /= std::sqrt(1+flapLoss*ratio*ratio);
        }
        const double exhaustThroat = config_.exhaustDischarge * valveArea(config_.exhaust, cyl.exhaustLift);
        // A closed restriction only uses the reflected pipe-wall pressure;
        // its cylinder primitive is unnecessary while both valves are closed.
        const auto cylinder = !(valveThroat <= 0 && exhaustThroat <= 0) ? cyl.state() : Primitive{};
        intake.right = {BoundaryType::prescribed, {}, restriction<variable>(inletEnd,cylinder,
                         valveThroat,runnerArea,inletEnd,false)};
        exhaust.left = {BoundaryType::prescribed, {}, restriction<variable>(cylinder, exhaustEnd,
                    exhaustThroat, exhaust.area(0), exhaustEnd, true)};
    }
    for (int bank = 0; bank < 2; ++bank) {
        if (tails_[bank] < 0) continue;
        auto& tail=pipes_[tails_[bank]];
        const auto collector=collectorState[bank];
        tail.left = {BoundaryType::ambient, collector};
        nextReflection_[bank+2]=reflectedPressure(reflection_[bank+2],port(tails_[bank],false),ambient,1,
                                                 config_.tailDiameter*0.5,dt,variable);
        tail.right.incomingPressure=0.5*(reflection_[bank+2]+nextReflection_[bank+2]);
        pipes_[resonators_[bank]].left = {BoundaryType::ambient, collector};
        if(crossover_[bank]>=0) {
            auto& duct=pipes_[crossover_[bank]];
            duct.left={BoundaryType::ambient,collector};
            duct.right={BoundaryType::ambient,config_.crossover==1?collectorState[1]:merge_.state(variable)};
        }
    }
    if (detailedProfiling_) profile_.couplingSeconds += elapsed(start);
    const auto pipeStart = detailedProfiling_ ? Clock::now() : Clock::time_point{};
#ifdef KINETRA_HAS_CUDA
    if(device_) {
        const bool valid=device_->stage(pipes_,dt,linear);
        if(detailedProfiling_) {
            const auto& timing=device_->timing();
            profile_.cudaUploadSeconds=timing.uploadMs*0.001;
            profile_.cudaComputeSeconds=timing.computeMs*0.001;
            profile_.cudaDownloadSeconds=timing.downloadMs*0.001;
            profile_.cudaSyncSeconds=timing.syncMs*0.001;
            profile_.cudaSubmitSeconds=timing.submitMs*0.001;
        }
        if(!valid) return false;
        for(std::size_t i=0;i<pipes_.size();++i) nextBalance_.ductHeat+=device_->stagedReport(i).heat;
    } else {
#endif
    if(dispatch_) {
        if(!dispatch_->stage(dt,linear,profile_.cpuAssistedGroups)) return false;
    } else {
        for(auto& pipe:pipes_) if(!pipe.stage(dt,linear,StepLimit::prepareNext)) return false;
    }
    for (const auto& pipe:pipes_) nextBalance_.ductHeat += pipe.wallHeat();
#ifdef KINETRA_HAS_CUDA
    }
#endif
    if (detailedProfiling_) profile_.pipeSeconds += elapsed(pipeStart);
    const auto thermoStart = detailedProfiling_ ? Clock::now() : Clock::time_point{};

    for (int i=0; i<inletCount; ++i) {
        const int duct = airboxes_[i];
        const auto& airbox = pipes_[duct];
        const auto inletFlux = flux(duct,true);
        nextPlenums_[plenumCount==2?i:0].gas += flux(duct,false)*(dt*airbox.area(airbox.size()));
        nextBalance_.ambient += inletFlux*(dt*airbox.area(0));
        nextState_.inletFlow[i] = -inletFlux.mass*airbox.area(0)/ambient.rho;
        nextState_.inletVelocity[i] = nextState_.inletFlow[i]/airbox.area(0);
    }
    nextState_.intakeFlow = nextState_.inletFlow[0]+nextState_.inletFlow[1];
    nextState_.intakeVelocity = (nextState_.inletVelocity[0]+nextState_.inletVelocity[1])/inletCount;
    nextState_.indicatedTorque = 0;
    nextState_.mechanicalForce = 0;
    nextState_.valveSeatVelocity = 0;
    const double pistonArea = config_.pistonArea();

    for (std::size_t i = 0; i < cylinders_.size(); ++i) {
        auto& cyl = nextCylinders_[i];
        const auto& intake = pipes_[runners_[i][0]];
        const auto& exhaust = pipes_[runners_[i][1]];
        const auto runner = stagedPort(runners_[i][1], true);
        double dynamic = 0;
        if (runner.p > 0 && runner.rho > 0 && std::isfinite(runner.u)) {
            const double gamma = runner.gamma(variable);
            const double sound = runner.soundSpeed(variable);
            if (sound > 0 && std::isfinite(sound)) {
                const double mach = runner.u / sound;
                const double stagnation = 1 + 0.5 * (gamma - 1) * mach * mach;
                if (stagnation > 0 && std::isfinite(stagnation))
                    dynamic = runner.p * (std::pow(stagnation, gamma / (gamma - 1)) - 1);
            }
        }
        nextState_.exhaustRunnerPressure[i] = runner.p - atmosphere;
        nextState_.exhaustRunnerDynamic[i] = dynamic;
        nextPlenums_[plenumCount==2?layout_[i].bank:0].gas += flux(runners_[i][0],true)*(-dt*intake.area(0));
        nextCollectors_[layout_[i].bank].gas += flux(runners_[i][1],false) * (dt * exhaust.area(exhaust.size()));
        auto incoming = flux(runners_[i][0],false) * (dt * intake.area(intake.size()));
        auto outgoing = flux(runners_[i][1],true) * (dt * exhaust.area(0));
        nextState_.exhaustValveMassFlow[i] = outgoing.mass / dt;
        nextState_.exhaustValveLift[i] = cyl.exhaustLift;
        const double lost = std::max(0.0, -incoming.mass) + std::max(0.0, outgoing.mass);
        if (lost >= cyl.gas.mass) return false;
        cyl.fuel *= 1 - lost / cyl.gas.mass;
        cyl.gas += incoming - outgoing;
        cyl.gas.momentum = 0;
        if (!physical(cyl.gas)) return false;

        const double phase = stagePhase_[i];
        const auto position = slider(config_, phase + delta);
        const double beforeWork = cyl.gas.energy;
        const double ratio = cyl.volume / position.volume;
        if constexpr (variable) {
            const auto gas = caloricGas(cyl.gas.fresh / cyl.gas.mass);
            cyl.gas.energy = cyl.gas.mass * adiabaticEnergy(beforeWork / cyl.gas.mass, gas, ratio);
        } else {
            cyl.gas.energy *= std::pow(ratio, gammaGas - 1);
        }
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
            cyl.chargeFresh = cyl.gas.fresh;
            cyl.chargeResidual = cyl.residualMass();
            cyl.burnProgress = 0;
            cyl.burnFuel = 0;
            nextState_.cylinderSpark[static_cast<std::size_t>(i)] = true;
            if (fuelEnabled) {
                constexpr double stoichiometric = 14.7;
                const double amount = cyl.gas.fresh / config_.airFuelRatio;
                const double sensible = amount * (variable ? caloricGas(0).energy(roomTemperature) : cvGas * roomTemperature);
                cyl.gas.mass += amount;
                cyl.gas.energy += sensible;
                cyl.fuel += amount;
                cyl.burnFuel = std::min(cyl.fuel, cyl.gas.fresh / stoichiometric);
                cyl.burnScale = 0.97 + 0.06 * draw(cyl.randomState);
                nextState_.fuelUsed += amount;
                nextBalance_.fuel += amount;
                nextBalance_.fuelSensible += sensible;
                nextState_.cylinderFueling[static_cast<std::size_t>(i)] = true;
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
        nextState_.cylinderBurning[static_cast<std::size_t>(i)] = cyl.burnFuel > 0 && cyl.burnProgress < 1;
        const auto thermodynamic = cyl.state();
        const double surface = 2 * pistonArea + 4 * cyl.volume / config_.bore;
        const double heat = config_.heatTransfer * surface * (config_.wallTemperature - thermodynamic.temperature(variable)) * dt;
        cyl.gas.energy += heat;
        nextBalance_.cylinderHeat += heat;
        if (!physical(cyl.gas)) return false;
        nextState_.cylinderPressure[i] = thermodynamic.p;
        nextState_.mechanicalForce += (thermodynamic.p - atmosphere) * pistonArea;
        const auto& prior = cylinders_[i];
        if (cyl.intakeLift < seatLift && prior.intakeLift >= seatLift)
            nextState_.valveSeatVelocity += (prior.intakeLift - cyl.intakeLift) / dt;
        if (cyl.exhaustLift < seatLift && prior.exhaustLift >= seatLift)
            nextState_.valveSeatVelocity += (prior.exhaustLift - cyl.exhaustLift) / dt;
    }

    nextState_.exhaustPressure = 0;
    nextState_.exhaustTemperature = 0;
    for(int bank=0;bank<2;++bank) {
        const int duct=crossover_[bank];
        if(duct<0) continue;
        auto& destination=config_.crossover==1?nextCollectors_[1]:nextMerge_;
        nextCollectors_[bank].gas+=flux(duct,true)*(-dt*pipes_[duct].area(0));
        destination.gas+=flux(duct,false)*(dt*pipes_[duct].area(pipes_[duct].size()));
    }
    if(config_.crossover==2) {
        nextMerge_.gas.momentum=0;
        if(!physical(nextMerge_.gas)) return false;
    }
    int activeBanks = 0;
    for (int bank = 0; bank < 2; ++bank) {
        if (tails_[bank] < 0) continue;
        ++activeBanks;
        const auto& tail = pipes_[tails_[bank]];
        const auto& resonator = pipes_[resonators_[bank]];
        auto& tank = nextCollectors_[bank];
        tank.gas += flux(tails_[bank],true) * (-dt * tail.area(0))
                  + flux(resonators_[bank],true) * (-dt * resonator.area(0));
        tank.gas.momentum = 0;
        if (!physical(tank.gas)) return false;
        const double exitArea = tail.area(tail.size());
        const auto outletFlux=flux(tails_[bank],false);
        nextBalance_.ambient += outletFlux * (-dt * exitArea);
        const auto exit = port(tails_[bank],false);
        nextState_.exhaustMassFlow[bank] = outletFlux.mass * exitArea;
        nextState_.exhaustOutletPressure[bank] = exit.p;
        nextState_.exhaustOutletDensity[bank] = exit.rho;
        nextState_.exhaustOutletTemperature[bank] = exit.temperature(variable);
        nextState_.exhaustFlow[bank] = outletFlux.mass * exitArea / exit.rho;
        nextState_.exhaustVelocity[bank] = nextState_.exhaustFlow[bank] / exitArea;
        const auto exhaust = tank.state(variable);
        nextState_.exhaustPressure += exhaust.p;
        nextState_.exhaustTemperature += exhaust.temperature(variable);
    }
    nextState_.exhaustPressure /= activeBanks;
    nextState_.exhaustTemperature /= activeBanks;
    for (int i=0; i<plenumCount; ++i) {
        auto& tank = nextPlenums_[i];
        tank.gas.momentum = 0;
        if (!physical(tank.gas)) return false;
        nextState_.plenumPressure[i] = tank.state(variable).p;
    }
    if (plenumCount==1) nextState_.plenumPressure[1]=nextState_.plenumPressure[0];
    nextState_.intakePressure = 0.5*(nextState_.plenumPressure[0]+nextState_.plenumPressure[1]);
    nextState_.frictionTorque = friction;
    nextState_.shaftTorque = nextState_.indicatedTorque - friction;
    nextState_.brakeTorque = brake;
    nextState_.starterTorque = starter;
    nextState_.drivelineTorque = drivelineTorque;
    nextState_.omega = std::max(0.0, state_.omega
        + (nextState_.shaftTorque + starter - brake + drivelineTorque) * dt / inertia);
    nextState_.power = nextState_.shaftTorque * nextState_.omega;
    nextState_.running = nextState_.ignitionOn && !nextState_.starterActive && nextState_.rpm() > 110.0;
    nextState_.angle = wrap(state_.angle + delta, cycle);
    nextState_.time += dt;
    if (detailedProfiling_) profile_.cylinderSeconds += elapsed(thermoStart);
    return true;
}

void Engine::commit() {
#ifdef KINETRA_HAS_CUDA
    if(device_) device_->commit();
    else
#endif
    for (auto& pipe : pipes_) pipe.commit();
    std::swap(cylinders_, nextCylinders_);
    plenums_ = nextPlenums_;
    collectors_ = nextCollectors_;
    merge_=nextMerge_;
    reflection_=nextReflection_;
    state_ = nextState_;
    balance_ = nextBalance_;
    idleIntegral_ = nextIdleIntegral_;
    idleRpmFilter_ = nextIdleRpmFilter_;
    idleRpmRate_ = nextIdleRpmRate_;
    ++profile_.steps;
}

Gas Engine::inventory() const {
    auto total = plenums_[0].gas + plenums_[1].gas;
    if(config_.crossover==2) total+=merge_.gas;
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
