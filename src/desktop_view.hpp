#pragma once

#include "desktop_math.hpp"
#include "kinetra/engine.hpp"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <filesystem>
#include <memory>

namespace kinetra::desktop {

enum class View { exterior, transparent, cutaway, exploded, cylinderPressure,
                  pipePressure, temperature, velocity, density, cylinder };

struct Sample {
    float pressure{}, temperature{}, velocity{}, density{};
};

struct Snapshot {
    EngineState state, previous;
    EngineProfile profile;
    std::vector<Sample> cylinders;
    std::vector<std::vector<Sample>> pipes;
    double rpm{}, torque{}, power{}, fuelRate{}, throughput{}, cfdRate{};
    std::size_t cells{};
};

struct ViewSettings {
    View mode{View::cutaway};
    int cylinder{}, pipe{-1};
    double opacity{0.25};
    bool block{true}, heads{true}, pistons{true}, crank{true}, valves{true}, intake{true}, exhaust{true};
};

class Renderer {
public:
    explicit Renderer(HWND window);
    ~Renderer();
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;
    void rebuild(const Engine& engine);
    void orbit(float dx, float dy);
    void pan(float dx, float dy);
    void zoom(float ticks);
    void home();
    void setResolution(double scale);
    bool capture(const std::filesystem::path& path) const;
    void draw(const Snapshot& snapshot, const ViewSettings& settings, double animationFraction);
    [[nodiscard]] double gpuMs() const;
    [[nodiscard]] std::array<double,3> gpuPassMs() const;
    [[nodiscard]] double cpuMs() const;
    [[nodiscard]] const char* driver() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace kinetra::desktop
