#pragma once

#include "kinetra/pipe.hpp"

#include <array>
#include <memory>

namespace kinetra {

struct CudaTiming {
    double uploadMs{}, computeMs{}, downloadMs{}, syncMs{}, submitMs{};
};

struct DevicePipeReport {
    Primitive left, right;
    Gas leftFlux, rightFlux;
    double stableStep{}, heat{};
    int valid{};
};

class CudaNetwork {
public:
    explicit CudaNetwork(std::span<const Pipe> pipes);
    ~CudaNetwork();
    CudaNetwork(const CudaNetwork&) = delete;
    CudaNetwork& operator=(const CudaNetwork&) = delete;
    [[nodiscard]] bool stage(std::span<const Pipe> boundaries,double dt,bool linear);
    void commit();
    // The graph path is intended for steady, prescribed boundary conditions.
    // Its result is committed only if every stage passes physical-state checks.
    void advanceFixed(std::span<const Pipe> boundaries,double dt,int steps);
    [[nodiscard]] const DevicePipeReport& report(std::size_t pipe) const;
    [[nodiscard]] const DevicePipeReport& stagedReport(std::size_t pipe) const;
    void download(std::span<Pipe> pipes);
    [[nodiscard]] const CudaTiming& timing() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace kinetra
