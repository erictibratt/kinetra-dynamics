#pragma once

#include "desktop_view.hpp"
#include "win_audio.hpp"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace kinetra::desktop {

enum class Script { none, start, fullLoad };

struct RuntimeControl {
    Control engine;
    AudioMix audio;
    double speed{1};
    bool paused{true};
    bool sound{true};
    bool testTone{};
    bool dynamometer{};
    Script script{Script::none};
    bool cuda{};
    unsigned threads{4};
    double dynoRpm{3000};
    int cylinder{}, pipe{};
    double cellFraction{0.5};
};

struct Probe {
    float angle{}, cylinderPressure{}, volume{}, intakePressure{}, exhaustPressure{}, temperature{}, velocity{};
};

struct Published {
    Snapshot frame;
    std::array<AudioFrame,512> waveform{};
    std::array<Probe,512> probes{};
    std::string recording, error;
    bool cuda{};
    unsigned threads{1};
    std::chrono::steady_clock::time_point at{};
};

class Bench {
public:
    Bench(EngineConfig cfg, AudioQueue& queue, std::filesystem::path impulseResponse = {},
          ExhaustSource exhaustSource = ExhaustSource::runner);
    ~Bench();
    void submit(RuntimeControl controls);
    void reset(EngineConfig cfg);
    void singleStep();
    void toggleRecording(std::filesystem::path target);
    Published read() const;

private:
    void run(std::stop_token stop, EngineConfig config);
    AudioQueue& audio_;
    std::filesystem::path impulseResponse_;
    ExhaustSource exhaustSource_;
    mutable std::mutex mutex_;
    RuntimeControl control_;
    std::optional<EngineConfig> configuration_;
    std::optional<std::filesystem::path> recordTarget_;
    bool single_{};
    Published published_;
    std::condition_variable cv_;
    std::jthread worker_;
};

} // namespace kinetra::desktop
