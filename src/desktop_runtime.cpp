#include "desktop_runtime.hpp"
#include "kinetra/scenario.hpp"

#include <algorithm>
#include <numeric>
#include <utility>

namespace kinetra::desktop {
namespace {

using Clock = std::chrono::steady_clock;

struct Average {
    double torque{}, rpm{}, power{}, fuelRate{}, rpmIntegral{}, torqueIntegral{}, powerIntegral{}, lastFuel{};
    double duration{}, reportTime{};
    void step(const EngineState& state,double dt) {
        rpmIntegral+=state.rpm()*dt;
        torqueIntegral+=state.shaftTorque*dt;
        powerIntegral+=state.power*dt;
        duration+=dt;
        if(duration<0.042) return;
        rpm=rpmIntegral/duration;
        torque=torqueIntegral/duration;
        power=powerIntegral/duration;
        fuelRate=(state.fuelUsed-lastFuel)/(state.time-reportTime);
        lastFuel=state.fuelUsed;
        reportTime=state.time;
        duration=rpmIntegral=torqueIntegral=powerIntegral=0;
    }
};

Sample sample(Primitive w,bool variable) {
    return {static_cast<float>(w.p),static_cast<float>(w.temperature(variable)),
            static_cast<float>(w.u),static_cast<float>(w.rho)};
}

Snapshot snapshot(const Engine& engine,const EngineState& previous,const Average& average,double throughput,double rate) {
    Snapshot result;
    result.state=engine.state();
    result.previous=previous;
    result.profile=engine.profile();
    result.rpm=average.rpm;
    result.torque=average.torque;
    result.power=average.power;
    result.fuelRate=average.fuelRate;
    result.throughput=throughput;
    result.cfdRate=rate;
    result.cells=engine.cellCount();
    for (const auto& cyl:engine.cylinders()) result.cylinders.push_back(sample(cyl.state(),cyl.variableGas));
    for (const auto& pipe:engine.pipes()) {
        auto& cells=result.pipes.emplace_back();
        cells.reserve(pipe.size());
        for(int i=0;i<pipe.size();++i) cells.push_back(sample(pipe.at(i),pipe.variableGas()));
    }
    return result;
}

} // namespace

Bench::Bench(EngineConfig cfg,AudioQueue& queue,std::filesystem::path impulseResponse,ExhaustSource exhaustSource)
    : audio_(queue),impulseResponse_(std::move(impulseResponse)),exhaustSource_(exhaustSource) {
    worker_=std::jthread([this,config=std::move(cfg)](std::stop_token stop){run(stop,config);});
}

Bench::~Bench() {
    worker_.request_stop();
    cv_.notify_one();
    if(worker_.joinable()) worker_.join();
}

void Bench::submit(RuntimeControl controls) {
    {
        std::lock_guard lock(mutex_);
        control_=controls;
    }
    cv_.notify_one();
}

void Bench::reset(EngineConfig cfg) {
    {
        std::lock_guard lock(mutex_);
        configuration_=std::move(cfg);
    }
    cv_.notify_one();
}

void Bench::singleStep() {
    {
        std::lock_guard lock(mutex_);
        single_=true;
    }
    cv_.notify_one();
}

void Bench::toggleRecording(std::filesystem::path target) {
    {
        std::lock_guard lock(mutex_);
        recordTarget_=std::move(target);
    }
    cv_.notify_one();
}

Published Bench::read() const {
    std::lock_guard lock(mutex_);
    return published_;
}

void Bench::run(std::stop_token stop,EngineConfig config) {
    try {
        auto engine=std::make_unique<Engine>(std::move(config));
        const auto makeMixer = [&] {
            auto mixer=std::make_unique<Acoustics>(deviceRate,1.65,0,engine->config().intakeBranches()==2,
                                                   inlineEvenFireLayout(engine->config()), boxerSixLayout(engine->config()));
            mixer->setExhaustSource(exhaustSource_);
            if(!impulseResponse_.empty()) mixer->loadImpulseResponse(impulseResponse_);
            return mixer;
        };
        auto mixer=makeMixer();
        std::unique_ptr<WavWriter> recording;
        std::array<AudioFrame,512> waveform{};
        std::array<Probe,512> probes{};
        std::size_t sampleIndex{};
        std::size_t probeIndex{};
        Average average;
        EngineState previous{};
        auto lastPublish=Clock::now(), lastClock=lastPublish;
        double target=0, simSince=0, toneTime=0, nextProbe=0;
        std::uint64_t lastSteps=0;
        bool first=true, faulted=false, wasProducing=false;
        bool gpu=false;
        std::optional<bool> rejectedBackend;
        unsigned threads=1;
        engine->enableProfiling(true);
        while (!stop.stop_requested()) {
            std::optional<EngineConfig> pending;
            std::optional<std::filesystem::path> record;
            RuntimeControl controls;
            bool single=false;
            {
                std::lock_guard lock(mutex_);
                pending.swap(configuration_);
                record.swap(recordTarget_);
                controls=control_;
                single=std::exchange(single_,false);
            }
            if(pending) {
                if(recording) { recording->finish(); recording.reset(); }
                engine=std::make_unique<Engine>(std::move(*pending));
                engine->enableProfiling(true);
                mixer=makeMixer();
                average={};
                lastSteps=0;
                simSince=target=0;
                previous={};
                waveform={};
                sampleIndex=0;
                probes={};
                probeIndex=0;
                nextProbe=0;
                first=true;
                faulted=false;
                wasProducing=false;
                gpu=false;
                rejectedBackend.reset();
                threads=1;
                std::lock_guard lock(mutex_);
                published_.error.clear();
                published_.recording.clear();
            }
            if(record) {
                std::lock_guard lock(mutex_);
                try {
                    if(recording) {
                        recording->finish();
                        recording.reset();
                        published_.recording.clear();
                    } else {
                        recording=std::make_unique<WavWriter>(*record,deviceRate);
                        published_.recording=record->filename().string();
                    }
                } catch(const std::exception& cause) {
                    published_.error=cause.what();
                    recording.reset();
                }
            }
            const auto now=Clock::now();
            if(rejectedBackend&&*rejectedBackend!=controls.cuda) {
                rejectedBackend.reset();
                std::lock_guard lock(mutex_);
                published_.error.clear();
            }
            if((controls.cuda!=gpu||(!controls.cuda&&controls.threads!=threads))&&!faulted&&!rejectedBackend) {
                try {
                    if(controls.cuda!=gpu) engine->setCuda(controls.cuda);
                    gpu=controls.cuda;
                    if(!gpu&&controls.threads!=threads) {
                        engine->setThreadCount(controls.threads);
                        threads=controls.threads;
                    }
                } catch(const std::exception& cause) {
                    rejectedBackend=controls.cuda;
                    std::lock_guard lock(mutex_);
                    published_.error=cause.what();
                }
            }
            const auto wall=std::chrono::duration<double>(now-lastClock).count();
            lastClock=now;
            const bool running=!controls.paused&&!faulted;
            const bool producing=running&&controls.sound&&!controls.testTone&&controls.speed==1;
            const double lead=producing&&!wasProducing?0.035:0.0;
            wasProducing=producing;
            if(running) target=std::min(engine->state().time+0.046,target+wall*controls.speed+lead);
            else target=engine->state().time;
            if(single&&!faulted) target+=1.0/30000;
            bool advanced=false;
            if(controls.dynamometer) {
                controls.engine.brake=std::clamp(controls.engine.brake+0.33*(engine->state().rpm()-controls.dynoRpm),0.0,650.0);
            }
            const auto deadline=Clock::now()+std::chrono::milliseconds(4);
            while(target-engine->state().time>1e-10&&Clock::now()<deadline) {
                try {
                    if(controls.script==Script::start) controls.engine=warmStart(engine->state());
                    else if(controls.script==Script::fullLoad) controls.engine=fullLoadSweep(engine->state());
                    const double step=engine->step(controls.engine,std::min(1.0/30000,target-engine->state().time));
                    const auto& state=engine->state();
                    average.step(state,step);
                    if(state.time>=nextProbe) {
                        const auto i=std::clamp(controls.cylinder,0,static_cast<int>(engine->cylinders().size()-1));
                        const auto p=std::clamp(controls.pipe,0,static_cast<int>(engine->pipes().size()-1));
                        const auto& cyl=engine->cylinders()[i];
                        const auto& cylinder=engine->layout()[i];
                        const auto w=engine->pipeProbe(p,controls.cellFraction);
                        probes[probeIndex++&(probes.size()-1)]={static_cast<float>(wrap(state.angle-cylinder.phase,cycle)/degrees),
                             static_cast<float>(cyl.state().p),static_cast<float>(cyl.volume),
                             static_cast<float>(state.plenumPressure[cylinder.bank]),
                             static_cast<float>(state.exhaustPressure),static_cast<float>(w.temperature(engine->config().gasModel==1)),
                             static_cast<float>(w.u)};
                        nextProbe+=0.00025;
                    }
                    const auto frames=mixer->update(state,controls.audio);
                    for(int i=0;i<frames.count;++i) {
                        const auto sound=frames.values[i];
                        waveform[sampleIndex++&(waveform.size()-1)]=sound;
                        if(recording) recording->append(sound);
                        if(producing&&audio_.size()<2000)
                            audio_.push(sound);
                    }
                    advanced=true;
                } catch(const std::exception& cause) {
                    faulted=true;
                    std::lock_guard lock(mutex_);
                    published_.error=cause.what();
                    break;
                }
            }
            if(controls.testTone || !running || !controls.sound || controls.speed!=1) {
                while(audio_.size()<idleRingFrames) {
                    toneTime+=1.0/deviceRate;
                    const float value=controls.testTone?static_cast<float>(0.12*std::sin(2*pi*440*toneTime)):0;
                    if(!audio_.push({value,value})) break;
                }
            }
            const double interval=std::chrono::duration<double>(now-lastPublish).count();
            if(first||interval>=0.028) {
                engine->refreshFields();
                auto result=snapshot(*engine,previous,average,
                      interval>0 ? (engine->state().time-simSince)/interval : 0,
                      interval>0 ? static_cast<double>(engine->profile().steps-lastSteps)/interval : 0);
                previous=engine->state();
                lastSteps=engine->profile().steps;
                simSince=engine->state().time;
                {
                    std::lock_guard lock(mutex_);
                    published_.frame=std::move(result);
                    published_.cuda=gpu;
                    published_.threads=threads;
                    for(std::size_t i=0;i<waveform.size();++i)
                        published_.waveform[i]=waveform[(sampleIndex+i)&(waveform.size()-1)];
                    for(std::size_t i=0;i<probes.size();++i)
                        published_.probes[i]=probes[(probeIndex+i)&(probes.size()-1)];
                    published_.at=now;
                }
                lastPublish=now;
                first=false;
            }
            if(!advanced || target-engine->state().time<1e-7) {
                std::unique_lock lock(mutex_);
                cv_.wait_for(lock,std::chrono::milliseconds(2));
            }
        }
        if(recording) recording->finish();
    } catch(const std::exception& cause) {
        std::lock_guard lock(mutex_);
        published_.error=cause.what();
    }
}

} // namespace kinetra::desktop
