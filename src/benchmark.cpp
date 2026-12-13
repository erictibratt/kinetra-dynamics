#include "kinetra/mechanics.hpp"
#include "kinetra/pipe.hpp"
#ifdef KINETRA_HAS_CUDA
#include "kinetra/cuda_backend.hpp"
#endif

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {

using namespace kinetra;
using Clock=std::chrono::steady_clock;
constexpr Primitive air{atmosphere/(gasR*roomTemperature),0,atmosphere,1};
constexpr double dx=0.02;
constexpr double dt=1.8e-5;

int positive(std::string_view value) {
    int number{};
    const auto parsed=std::from_chars(value.data(),value.data()+value.size(),number);
    if(parsed.ec!=std::errc{}||parsed.ptr!=value.data()+value.size()||number<1)
        throw std::invalid_argument("expected a positive integer");
    return number;
}

Pipe fixture(int n) {
    Pipe pipe(n*dx,n,0.002,air);
    pipe.left.type=pipe.right.type=BoundaryType::periodic;
    const int waves=std::max(1,n/128);
    for(int i=0;i<n;++i) {
        const double phase=2*pi*waves*(i+0.5)/n;
        const double p=250*std::sin(phase);
        pipe.set(i,{air.rho+p/(air.soundSpeed()*air.soundSpeed()),p/(air.rho*air.soundSpeed()),
                    air.p+p,0.5+0.2*std::cos(phase)});
    }
    return pipe;
}

double seconds(Clock::time_point start) { return std::chrono::duration<double>(Clock::now()-start).count(); }

void report(std::string_view backend,int n,int steps,double duration,const Pipe& pipe,Gas initial,
            double upload=0,double compute=0,double download=0,double sync=0,double dispatch=0,double error=0) {
    const auto final=pipe.integral();
    const auto updates=static_cast<double>(n)*steps;
    std::cout<<backend<<','<<n<<','<<steps<<','<<1e6*dt<<','<<duration<<','<<steps*dt/duration<<','
             <<updates/duration<<','<<(final.mass-initial.mass)/initial.mass<<','<<(final.energy-initial.energy)/initial.energy
             <<','<<upload<<','<<compute<<','<<download<<','<<sync<<','<<dispatch<<','<<error<<'\n';
}

} // namespace

int main(int argc,char** argv) {
    try {
        int steps=256, only=0;
        bool gpu=false,cpu=true;
        for(int i=1;i<argc;++i) {
            const std::string_view arg=argv[i];
            if(arg=="--cuda") gpu=true;
            else if(arg=="--gpu-only") { gpu=true; cpu=false; }
            else if(arg=="--steps"&&i+1<argc) steps=positive(argv[++i]);
            else if(arg=="--cells"&&i+1<argc) only=positive(argv[++i]);
            else throw std::invalid_argument("expected --steps N, --cells N, --cuda or --gpu-only");
        }
#ifndef KINETRA_HAS_CUDA
        if(gpu) throw std::runtime_error("configure with KINETRA_CUDA=ON for GPU benchmarks");
#endif
        if(only>2000000||steps>1000000) throw std::invalid_argument("benchmark request exceeds supported size");
        std::cout<<std::setprecision(10)
          <<"backend,cells,steps,dt_us,wall_s,real_time_factor,cell_updates_s,relative_mass_drift,relative_energy_drift,"
            "upload_ms,compute_ms,download_ms,sync_ms,submit_ms,max_cpu_pressure_delta_pa\n";
        const std::array<int,7> counts{500,1000,2000,5000,10000,50000,100000};
        const auto run=[&](int n) {
            auto reference=fixture(n);
            const auto initial=reference.integral();
            if(cpu) {
                const auto start=Clock::now();
                for(int s=0;s<steps;++s) {
                    if(!reference.stage(dt)) throw std::runtime_error("CPU benchmark lost physical state");
                    reference.commit();
                }
                const double time=seconds(start);
                report("cpu",n,steps,time,reference,initial,0,time*1000);
            }
#ifdef KINETRA_HAS_CUDA
            if(gpu) {
                auto result=fixture(n);
                CudaNetwork device({&result,1});
                const auto start=Clock::now();
                device.advanceFixed({&result,1},dt,steps);
                device.download({&result,1});
                const double time=seconds(start);
                const auto phase=device.timing();
                double error{};
                if(cpu) for(int i=0;i<n;++i) error=std::max(error,std::abs(reference.at(i).p-result.at(i).p));
                report("cuda",n,steps,time,result,initial,phase.uploadMs,phase.computeMs,phase.downloadMs,phase.syncMs,phase.submitMs,error);
                if(cpu&&error>5e-6) throw std::runtime_error("CPU and CUDA pipe states diverged");
            }
#endif
        };
        if(only) run(only);
        else for(auto n:counts) run(n);
        return 0;
    } catch(const std::exception& cause) {
        std::cerr<<"Kinetra benchmark: "<<cause.what()<<'\n';
        return 1;
    }
}
