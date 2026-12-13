#include "kinetra/cuda_backend.hpp"
#include <cuda_runtime.h>

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <string>
#include <utility>

namespace kinetra {
namespace {

using Clock=std::chrono::steady_clock;
constexpr int blockSize=128;

struct Segment { int offset, count; double dx; };
struct Ends { Boundary left,right; };
struct BoundaryFlux { Gas left,right; };

void check(cudaError_t code,const char* operation) {
    if(code!=cudaSuccess) throw std::runtime_error(std::string(operation)+": "+cudaGetErrorString(code));
}

template<typename T> struct DeviceArray {
    T* pointer{};
    DeviceArray()=default;
    ~DeviceArray() { if(pointer) cudaFree(pointer); }
    void allocate(std::size_t size) {
        check(cudaMalloc(reinterpret_cast<void**>(&pointer),size*sizeof(T)),"CUDA allocation");
    }
};

template<typename T> struct PinnedArray {
    T* pointer{};
    PinnedArray()=default;
    ~PinnedArray() { if(pointer) cudaFreeHost(pointer); }
    void allocate(std::size_t size) {
        check(cudaMallocHost(reinterpret_cast<void**>(&pointer),size*sizeof(T)),"CUDA pinned allocation");
    }
};

template<bool variable, class State>
__device__ Primitive get(const State* q,Segment pipe,Ends ends,int cell) {
    if(cell<0) return ends.left.type==BoundaryType::periodic
       ? primitive(q[pipe.offset+pipe.count-1],variable) : outside(primitive(q[pipe.offset],variable),ends.left,-1,variable);
    if(cell>=pipe.count) return ends.right.type==BoundaryType::periodic
       ? primitive(q[pipe.offset],variable) : outside(primitive(q[pipe.offset+pipe.count-1],variable),ends.right,1,variable);
    return primitive(q[pipe.offset+cell],variable);
}

struct Faces { Primitive left,right; };

template<bool variable> __device__ Faces endpoints(Primitive before,Primitive center,Primitive after,bool linear) {
    if(!linear) return {center,center};
    const auto gradient=slope(before,center,after,variable);
    return {reconstruct(center,gradient,-0.5,variable),reconstruct(center,gradient,0.5,variable)};
}

template<bool variable>
__device__ Gas numericalFlux(Faces previous,Faces current,int face,Segment pipe,Ends ends) {
    if(face==0&&ends.left.type!=BoundaryType::periodic) {
        return ends.left.type==BoundaryType::prescribed ? ends.left.flow
            : hllc(outside(current.left,ends.left,-1,variable),current.left,variable);
    }
    if(face==pipe.count&&ends.right.type!=BoundaryType::periodic) {
        return ends.right.type==BoundaryType::prescribed ? ends.right.flow
            : hllc(previous.right,outside(previous.right,ends.right,1,variable),variable);
    }
    return hllc(previous.right,current.left,variable);
}

struct CellUpdate {
    Gas state;
    BoundaryFlux flux;
    double heat;
};

template<bool variable, class State>
__device__ CellUpdate eulerStep(const State* source,Segment pipe,Ends edges,int cell,
                               PipeCell geom,double dt,bool linear) {
    const auto w=get<variable>(source,pipe,edges,cell);
    const auto before=get<variable>(source,pipe,edges,cell-1), after=get<variable>(source,pipe,edges,cell+1);
    const auto current=endpoints<variable>(before,w,after,linear);
    Faces previous{}, following{};
    if(cell>0||edges.left.type==BoundaryType::periodic) {
        const auto neighbor=(cell==0?pipe.count-1:cell-1);
        previous=endpoints<variable>(get<variable>(source,pipe,edges,neighbor-1),before,w,linear);
    }
    if(cell+1<pipe.count||edges.right.type==BoundaryType::periodic) {
        const auto neighbor=(cell+1==pipe.count?0:cell+1);
        following=endpoints<variable>(w,after,get<variable>(source,pipe,edges,neighbor+1),linear);
    }
    const auto left=numericalFlux<variable>(previous,current,cell,pipe,edges);
    const auto right=numericalFlux<variable>(current,following,cell+1,pipe,edges);
    const Gas initial=source[pipe.offset+cell];
    return {initial+pipeRhs(w,geom,left,right,variable)*dt,{left,right},
            geom.heat*(geom.wallTemperature-w.temperature(variable))/geom.inverseVolume};
}

template<bool variable>
__global__ void advanceStage(const Gas* initial,const Gas* source,Gas* target,const PipeCell* geometry,
                            const Segment* segments,const Ends* boundaries,BoundaryFlux* portFlux,
                            double* wallHeat,int* valid,double dt,bool linear,bool second) {
    const auto pipe=segments[blockIdx.y];
    const auto edges=boundaries[blockIdx.y];
    const int cell=blockIdx.x*blockDim.x+threadIdx.x;
    if(cell>=pipe.count) return;
    const int i=pipe.offset+cell;
    const auto step=eulerStep<variable>(source,pipe,edges,cell,geometry[i],dt,linear);
    const auto result=second?(initial[i]+step.state)*0.5:step.state;
    if(!physical(result)) {
        atomicExch(valid,0);
        target[i]=initial[i];
        return;
    }
    target[i]=result;
    if(cell==0) {
        if(second) portFlux[blockIdx.y].left=(portFlux[blockIdx.y].left+step.flux.left)*0.5;
        else portFlux[blockIdx.y].left=step.flux.left;
    }
    if(cell==pipe.count-1) {
        if(second) portFlux[blockIdx.y].right=(portFlux[blockIdx.y].right+step.flux.right)*0.5;
        else portFlux[blockIdx.y].right=step.flux.right;
    }
    wallHeat[i]=second?(step.heat+wallHeat[i])*0.5*dt:step.heat;
}

__device__ void reduceReport(double* rates,double* heating,double rate,double heat) {
    const int lane=threadIdx.x;
    rates[lane]=rate;
    heating[lane]=heat;
    __syncthreads();
    for(int offset=blockDim.x/2;offset>0;offset/=2) {
        if(lane<offset) {
            rates[lane]=upper(rates[lane],rates[lane+offset]);
            heating[lane]+=heating[lane+offset];
        }
        __syncthreads();
    }
}

__global__ void inspect(const Gas* state,const PipeCell* geometry,const Segment* segments,
                        const BoundaryFlux* flux,const double* heat,const int* valid,
                        DevicePipeReport* reports,bool variable) {
    const auto pipe=segments[blockIdx.x];
    const int lane=threadIdx.x;
    __shared__ double rates[blockSize], heating[blockSize];
    if(!*valid) {
        if(lane==0) reports[blockIdx.x].valid=0;
        return;
    }
    double rate=0, energy=0;
    for(int cell=lane;cell<pipe.count;cell+=blockDim.x) {
        const int i=pipe.offset+cell;
        const auto w=primitive(state[i],variable);
        const auto local=geometry[i];
        rate=upper(rate,pipeRate(w,local,pipe.dx,variable));
        energy+=heat[i];
    }
    reduceReport(rates,heating,rate,energy);
    if(lane==0) {
        const auto boundary=flux[blockIdx.x];
        reports[blockIdx.x]={primitive(state[pipe.offset],variable),primitive(state[pipe.offset+pipe.count-1],variable),
                             boundary.left,boundary.right,0.44/rates[0],heating[0],1};
    }
}

// Shared storage has trivial initialization. Physics still exchanges Gas values.
struct SharedGas {
    double mass,momentum,energy,fresh;
    __device__ void store(Gas value) {
        mass=value.mass;
        momentum=value.momentum;
        energy=value.energy;
        fresh=value.fresh;
    }
    __device__ operator Gas() const { return {mass,momentum,energy,fresh}; }
};

template<bool variable>
__global__ void advanceShortPipes(const Gas* initial,Gas* output,const PipeCell* geometry,
                                 const Segment* segments,const Ends* boundaries,
                                 DevicePipeReport* reports,double dt,bool linear) {
    const auto pipe=segments[blockIdx.x];
    const auto edges=boundaries[blockIdx.x];
    const int cell=threadIdx.x;
    const int i=pipe.offset+cell;
    const bool active=cell<pipe.count;
    __shared__ SharedGas trial[blockSize];
    __shared__ SharedGas leftFlux,rightFlux;
    __shared__ double rates[blockSize],heating[blockSize];
    CellUpdate first{};
    PipeCell geom{};
    if(active) {
        geom=geometry[i];
        first=eulerStep<variable>(initial,pipe,edges,cell,geom,dt,linear);
        trial[cell].store(first.state);
    }
    if(__syncthreads_or(active&&!physical(first.state))) {
        if(cell==0) reports[blockIdx.x].valid=0;
        return;
    }

    CellUpdate second{};
    Gas final{};
    if(active) {
        second=eulerStep<variable>(trial,Segment{0,pipe.count,pipe.dx},edges,cell,geom,dt,linear);
        final=(initial[i]+second.state)*0.5;
    }
    if(__syncthreads_or(active&&!physical(final))) {
        if(cell==0) reports[blockIdx.x].valid=0;
        return;
    }

    double rate=0,heat=0;
    if(active) {
        output[i]=final;
        rate=pipeRate(primitive(final,variable),geom,pipe.dx,variable);
        heat=(first.heat+second.heat)*0.5*dt;
        if(cell==0) leftFlux.store((first.flux.left+second.flux.left)*0.5);
        if(cell==pipe.count-1) rightFlux.store((first.flux.right+second.flux.right)*0.5);
    }
    reduceReport(rates,heating,rate,heat);
    if(cell==0) {
        reports[blockIdx.x]={primitive(output[pipe.offset],variable),primitive(output[pipe.offset+pipe.count-1],variable),
                             leftFlux,rightFlux,0.44/rates[0],heating[0],1};
    }
}

} // namespace

struct CudaNetwork::Impl {
    cudaStream_t stream{};
    cudaEvent_t e0{},e1{},e2{},e3{};
    std::vector<Segment> segments;
    std::vector<DevicePipeReport> reports;
    DeviceArray<Gas> state,trial,end,checkpoint;
    DeviceArray<PipeCell> geometry;
    DeviceArray<Segment> deviceSegments;
    DeviceArray<Ends> deviceEnds;
    DeviceArray<int> valid;
    DeviceArray<BoundaryFlux> flux;
    DeviceArray<DevicePipeReport> deviceReports;
    DeviceArray<double> wallHeat;
    PinnedArray<Ends> pinnedEnds;
    PinnedArray<DevicePipeReport> pinnedReports;
    PinnedArray<Gas> pinnedField;
    CudaTiming time;
    int longest{},count{};
    std::size_t total{};
    bool staged{},variableGas{};

    ~Impl() {
        if(stream) cudaStreamSynchronize(stream);
        for(auto event:{e0,e1,e2,e3}) if(event) cudaEventDestroy(event);
        if(stream) cudaStreamDestroy(stream);
    }
    void open(std::span<const Pipe> pipes);
    void upload(std::span<const Pipe> pipes,bool resetValidity=true);
    void execute(const Gas* source,Gas* output,double dt,bool linear);
    template<bool variable> void executeStages(const Gas* source,Gas* output,double dt,bool linear);
    bool finish(const Gas* result,bool inspectState=true);
    void mark(cudaEvent_t event) { check(cudaEventRecord(event,stream),"record CUDA event"); }
};

void CudaNetwork::Impl::open(std::span<const Pipe> pipes) {
    if(pipes.empty()||pipes.size()>65535) throw std::invalid_argument("invalid CUDA network size");
    variableGas=pipes.front().variableGas();
    check(cudaStreamCreateWithFlags(&stream,cudaStreamNonBlocking),"create CUDA stream");
    for(auto* event:{&e0,&e1,&e2,&e3}) check(cudaEventCreate(event),"create CUDA event");
    count=static_cast<int>(pipes.size());
    std::vector<PipeCell> mesh;
    for(const auto& pipe:pipes) {
        if(pipe.variableGas()!=variableGas) throw std::invalid_argument("CUDA network requires a shared gas model");
        longest=std::max(longest,pipe.size());
        segments.push_back({static_cast<int>(total),pipe.size(),pipe.dx()});
        total+=pipe.state().size();
        mesh.insert(mesh.end(),pipe.cells().begin(),pipe.cells().end());
    }
    state.allocate(total);
    trial.allocate(total);
    end.allocate(total);
    checkpoint.allocate(total);
    geometry.allocate(total);
    deviceSegments.allocate(count);
    deviceEnds.allocate(count);
    deviceReports.allocate(count);
    valid.allocate(1);
    flux.allocate(count);
    wallHeat.allocate(total);
    pinnedEnds.allocate(count);
    pinnedReports.allocate(count);
    pinnedField.allocate(total);
    reports.resize(count);
    for(int i=0;i<count;++i) {
        const auto& pipe=pipes[i];
        std::copy(pipe.state().begin(),pipe.state().end(),pinnedField.pointer+segments[i].offset);
        reports[i]={pipe.at(0),pipe.at(pipe.size()-1),{},{},pipe.stableStep(),0,1};
    }
    check(cudaMemcpyAsync(state.pointer,pinnedField.pointer,total*sizeof(Gas),cudaMemcpyHostToDevice,stream),"upload pipe states");
    check(cudaMemcpyAsync(geometry.pointer,mesh.data(),total*sizeof(PipeCell),cudaMemcpyHostToDevice,stream),"upload pipe geometry");
    check(cudaMemcpyAsync(deviceSegments.pointer,segments.data(),count*sizeof(Segment),cudaMemcpyHostToDevice,stream),"upload pipe topology");
    check(cudaStreamSynchronize(stream),"initialize CUDA network");
}

void CudaNetwork::Impl::upload(std::span<const Pipe> pipes,bool resetValidity) {
    if(pipes.size()!=static_cast<std::size_t>(count)) throw std::invalid_argument("CUDA topology cannot change during a solve");
    for(int i=0;i<count;++i) {
        if(pipes[i].variableGas()!=variableGas) throw std::invalid_argument("CUDA gas model cannot change during a solve");
        if((pipes[i].left.type==BoundaryType::periodic)!=(pipes[i].right.type==BoundaryType::periodic) ||
           (pipes[i].left.type==BoundaryType::periodic && pipes[i].area(0)!=pipes[i].area(pipes[i].size())))
            throw std::invalid_argument("invalid periodic CUDA pipe");
        pinnedEnds.pointer[i]={pipes[i].left,pipes[i].right};
    }
    mark(e0);
    check(cudaMemcpyAsync(deviceEnds.pointer,pinnedEnds.pointer,count*sizeof(Ends),cudaMemcpyHostToDevice,stream),"upload pipe boundaries");
    if(resetValidity)
        check(cudaMemsetAsync(valid.pointer,1,sizeof(int),stream),"initialize CUDA admissibility flag");
    mark(e1);
}

void CudaNetwork::Impl::execute(const Gas* source,Gas* output,double dt,bool linear) {
    if(variableGas) executeStages<true>(source,output,dt,linear);
    else executeStages<false>(source,output,dt,linear);
}

template<bool variable>
void CudaNetwork::Impl::executeStages(const Gas* source,Gas* output,double dt,bool linear) {
    const dim3 grid((longest+blockSize-1)/blockSize,count);
    advanceStage<variable><<<grid,blockSize,0,stream>>>(source,source,trial.pointer,geometry.pointer,deviceSegments.pointer,
        deviceEnds.pointer,flux.pointer,wallHeat.pointer,valid.pointer,dt,linear,false);
    advanceStage<variable><<<grid,blockSize,0,stream>>>(source,trial.pointer,output,geometry.pointer,deviceSegments.pointer,
        deviceEnds.pointer,flux.pointer,wallHeat.pointer,valid.pointer,dt,linear,true);
}

bool CudaNetwork::Impl::finish(const Gas* result,bool inspectState) {
    if(inspectState)
        inspect<<<count,blockSize,0,stream>>>(result,geometry.pointer,deviceSegments.pointer,flux.pointer,
                                             wallHeat.pointer,valid.pointer,deviceReports.pointer,variableGas);
    check(cudaPeekAtLastError(),"launch CUDA pipe kernels");
    mark(e2);
    check(cudaMemcpyAsync(pinnedReports.pointer,deviceReports.pointer,count*sizeof(DevicePipeReport),cudaMemcpyDeviceToHost,stream),
                          "read CUDA pipe ports");
    mark(e3);
    const auto begin=Clock::now();
    check(cudaStreamSynchronize(stream),"CUDA pipe synchronization");
    time.syncMs+=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
    const auto measure=[&](cudaEvent_t a,cudaEvent_t b) {
        float ms{};
        check(cudaEventElapsedTime(&ms,a,b),"measure CUDA phase");
        return static_cast<double>(ms);
    };
    time.uploadMs+=measure(e0,e1);
    time.computeMs+=measure(e1,e2);
    time.downloadMs+=measure(e2,e3);
    for(int i=0;i<count;++i) if(!pinnedReports.pointer[i].valid) return false;
    return true;
}

CudaNetwork::CudaNetwork(std::span<const Pipe> pipes) : impl_(std::make_unique<Impl>()) { impl_->open(pipes); }
CudaNetwork::~CudaNetwork()=default;

bool CudaNetwork::stage(std::span<const Pipe> ports,double dt,bool linear) {
    auto& sys=*impl_;
    sys.staged=false;
    if(!(dt>0)||!std::isfinite(dt)) throw std::invalid_argument("invalid CUDA stage timestep");
    const bool shortPipes=sys.longest<=blockSize;
    const auto start=Clock::now();
    sys.upload(ports,!shortPipes);
    if(shortPipes) {
        const int threads=sys.longest<=64?64:blockSize;
        if(sys.variableGas)
            advanceShortPipes<true><<<sys.count,threads,0,sys.stream>>>(sys.state.pointer,sys.end.pointer,sys.geometry.pointer,
                sys.deviceSegments.pointer,sys.deviceEnds.pointer,sys.deviceReports.pointer,dt,linear);
        else
            advanceShortPipes<false><<<sys.count,threads,0,sys.stream>>>(sys.state.pointer,sys.end.pointer,sys.geometry.pointer,
                sys.deviceSegments.pointer,sys.deviceEnds.pointer,sys.deviceReports.pointer,dt,linear);
    } else {
        sys.execute(sys.state.pointer,sys.end.pointer,dt,linear);
    }
    sys.time.submitMs+=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    sys.staged=sys.finish(sys.end.pointer,!shortPipes);
    return sys.staged;
}

void CudaNetwork::commit() {
    auto& sys=*impl_;
    if(!sys.staged) throw std::runtime_error("no admissible CUDA pipe step to commit");
    std::swap(sys.state.pointer,sys.end.pointer);
    std::copy_n(sys.pinnedReports.pointer,sys.count,sys.reports.begin());
    sys.staged=false;
}

void CudaNetwork::advanceFixed(std::span<const Pipe> ports,double dt,int steps) {
    auto& sys=*impl_;
    if(!(dt>0)||steps<1) throw std::invalid_argument("invalid CUDA integration interval");
    sys.staged=false;
    check(cudaMemcpyAsync(sys.checkpoint.pointer,sys.state.pointer,sys.total*sizeof(Gas),cudaMemcpyDeviceToDevice,sys.stream),
          "checkpoint CUDA fields");
    cudaGraph_t graph{};
    cudaGraphExec_t executable{};
    const auto release=[&] {
        if(executable) cudaGraphExecDestroy(executable);
        if(graph) cudaGraphDestroy(graph);
    };
    try {
        const auto start=Clock::now();
        sys.upload(ports);
        check(cudaStreamBeginCapture(sys.stream,cudaStreamCaptureModeThreadLocal),"begin CUDA graph capture");
        constexpr int perBatch=32;
        for(int i=0;i<perBatch;++i) sys.execute(sys.checkpoint.pointer,sys.checkpoint.pointer,dt,true);
        check(cudaStreamEndCapture(sys.stream,&graph),"end CUDA graph capture");
        check(cudaGraphInstantiate(&executable,graph,0),"instantiate CUDA graph");
        for(int i=0;i<steps/perBatch;++i) check(cudaGraphLaunch(executable,sys.stream),"launch CUDA graph");
        for(int i=0;i<steps%perBatch;++i) sys.execute(sys.checkpoint.pointer,sys.checkpoint.pointer,dt,true);
        sys.time.submitMs+=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
        if(!sys.finish(sys.checkpoint.pointer)) throw std::runtime_error("CUDA fixed-step positivity check failed");
        std::swap(sys.state.pointer,sys.checkpoint.pointer);
        std::copy_n(sys.pinnedReports.pointer,sys.count,sys.reports.begin());
        release();
    } catch(...) {
        release();
        throw;
    }
}

const DevicePipeReport& CudaNetwork::report(std::size_t pipe) const { return impl_->reports.at(pipe); }
const DevicePipeReport& CudaNetwork::stagedReport(std::size_t pipe) const {
    if(!impl_->staged||pipe>=impl_->reports.size()) throw std::runtime_error("CUDA stage report is unavailable");
    return impl_->pinnedReports.pointer[pipe];
}

void CudaNetwork::download(std::span<Pipe> pipes) {
    auto& sys=*impl_;
    if(pipes.size()!=static_cast<std::size_t>(sys.count)) throw std::invalid_argument("CUDA topology mismatch");
    for(int i=0;i<sys.count;++i)
        if(pipes[i].size()!=sys.segments[i].count||pipes[i].variableGas()!=sys.variableGas)
            throw std::invalid_argument("CUDA download requires the same topology and gas model");
    const auto start=Clock::now();
    check(cudaMemcpyAsync(sys.pinnedField.pointer,sys.state.pointer,sys.total*sizeof(Gas),cudaMemcpyDeviceToHost,sys.stream),
          "download CUDA pipe fields");
    check(cudaStreamSynchronize(sys.stream),"synchronize CUDA field download");
    sys.time.downloadMs+=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    for(int i=0;i<sys.count;++i) {
        const auto segment=sys.segments[i];
        pipes[i].replaceState({sys.pinnedField.pointer+segment.offset,static_cast<std::size_t>(segment.count)});
    }
}
const CudaTiming& CudaNetwork::timing() const { return impl_->time; }

} // namespace kinetra
