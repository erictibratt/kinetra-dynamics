#include "win_audio.hpp"
#include "kinetra/audio_probe.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#include <mmddk.h>
#include <audioclient.h>
#include <mmdeviceapi.h>
#include <ks.h>
#include <ksmedia.h>
#include <wrl/client.h>

#include <charconv>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <sstream>
#include <string>
#include <string_view>

namespace {

using Microsoft::WRL::ComPtr;
using kinetra::desktop::AudioQueue;
using kinetra::desktop::WavePlayer;
using kinetra::desktop::deviceRate;

constexpr double maximumLatency = 0.6;
constexpr int firstProbe = deviceRate / 2;
constexpr int probeInterval = deviceRate * 7 / 10;

void checked(HRESULT result, const char* operation) {
    if (SUCCEEDED(result)) return;
    std::ostringstream error;
    error << operation << " failed (HRESULT 0x" << std::hex << static_cast<unsigned long>(result) << ')';
    throw std::runtime_error(error.str());
}

struct ComApartment {
    ComApartment() { checked(CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED), "COM initialization"); }
    ~ComApartment() { CoUninitialize(); }
};

class Counter {
public:
    Counter() {
        LARGE_INTEGER frequency{};
        if (!QueryPerformanceFrequency(&frequency) || frequency.QuadPart <= 0)
            throw std::runtime_error("QueryPerformanceFrequency failed");
        scale_ = 1.0 / static_cast<double>(frequency.QuadPart);
    }

    double seconds() const {
        LARGE_INTEGER ticks{};
        if (!QueryPerformanceCounter(&ticks)) throw std::runtime_error("QueryPerformanceCounter failed");
        return static_cast<double>(ticks.QuadPart) * scale_;
    }

private:
    double scale_{};
};

HWAVEOUT waveDevice(unsigned id) { return reinterpret_cast<HWAVEOUT>(static_cast<UINT_PTR>(id)); }

unsigned resolveDevice(unsigned id) {
    if (id == WAVE_MAPPER) {
        DWORD preferred{}, flags{};
        if (waveOutMessage(waveDevice(id), DRVM_MAPPER_PREFERRED_GET,
                reinterpret_cast<DWORD_PTR>(&preferred), reinterpret_cast<DWORD_PTR>(&flags)) != MMSYSERR_NOERROR)
            throw std::runtime_error("no default WaveOut output available; use --devices to list outputs");
        id = preferred;
    }
    if (id >= waveOutGetNumDevs()) throw std::runtime_error("WaveOut output is unavailable");
    return id;
}

std::wstring endpointId(unsigned id, bool input) {
    const auto query = [id, input](UINT message, DWORD_PTR value, DWORD_PTR size) {
        if (input) return waveInMessage(reinterpret_cast<HWAVEIN>(static_cast<UINT_PTR>(id)), message, value, size);
        return waveOutMessage(waveDevice(id), message, value, size);
    };
    DWORD bytes{};
    if (query(DRV_QUERYFUNCTIONINSTANCEIDSIZE, reinterpret_cast<DWORD_PTR>(&bytes), 0) != MMSYSERR_NOERROR ||
        bytes < sizeof(wchar_t)) throw std::runtime_error("could not resolve the waveform device to a Windows audio endpoint");
    std::vector<wchar_t> endpoint((bytes + sizeof(wchar_t) - 1) / sizeof(wchar_t) + 1);
    if (query(DRV_QUERYFUNCTIONINSTANCEID, reinterpret_cast<DWORD_PTR>(endpoint.data()), bytes) != MMSYSERR_NOERROR ||
        endpoint.front() == 0)
        throw std::runtime_error("could not read the Windows audio endpoint ID");
    return endpoint.data();
}

struct SampleFormat {
    unsigned rate, channels, align, bytes;
    bool floating;

    explicit SampleFormat(const WAVEFORMATEX& wave)
        : rate(wave.nSamplesPerSec), channels(wave.nChannels), align(wave.nBlockAlign),
          bytes(wave.wBitsPerSample / 8), floating(wave.wFormatTag == WAVE_FORMAT_IEEE_FLOAT) {
        bool pcm = wave.wFormatTag == WAVE_FORMAT_PCM;
        if (wave.wFormatTag == WAVE_FORMAT_EXTENSIBLE &&
            wave.cbSize >= sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX)) {
            const auto& ext = reinterpret_cast<const WAVEFORMATEXTENSIBLE&>(wave);
            pcm = IsEqualGUID(ext.SubFormat, KSDATAFORMAT_SUBTYPE_PCM);
            floating = IsEqualGUID(ext.SubFormat, KSDATAFORMAT_SUBTYPE_IEEE_FLOAT);
        }
        if (rate < 8000 || rate > 384000 || channels == 0 || bytes * channels != align ||
            !((floating && bytes == 4) || (pcm && bytes >= 2 && bytes <= 4)))
            throw std::runtime_error("unsupported WASAPI mix format; expected 16/24/32-bit PCM or float32");
    }

    float sample(const BYTE* data) const {
        if (floating) {
            float value{};
            std::memcpy(&value, data, sizeof(value));
            return std::isfinite(value) ? value : 0;
        }
        if (bytes == 2) {
            std::int16_t value{};
            std::memcpy(&value, data, sizeof(value));
            return value / 32768.0f;
        }
        if (bytes == 3) {
            const int value = data[0] | (data[1] << 8) | (data[2] << 16);
            return (value - ((value & 0x800000) ? 0x1000000 : 0)) / 8388608.0f;
        }
        std::int32_t value{};
        std::memcpy(&value, data, sizeof(value));
        return static_cast<float>(value / 2147483648.0);
    }
};

struct Anchor { std::size_t sample; double time; };
struct Segment {
    std::vector<float> mono;
    std::vector<Anchor> anchors;
    UINT64 endPosition{};
};

class EndpointCapture {
public:
    EndpointCapture(const std::wstring& endpoint, bool renderLoopback) {
        ComPtr<IMMDeviceEnumerator> enumerator;
        checked(CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL,
                IID_PPV_ARGS(enumerator.GetAddressOf())), "creating Windows audio device enumerator");
        ComPtr<IMMDevice> device;
        checked(enumerator->GetDevice(endpoint.c_str(), device.GetAddressOf()), "opening the exact capture endpoint");
        checked(device->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr,
                reinterpret_cast<void**>(client_.GetAddressOf())), "activating WASAPI capture");
        WAVEFORMATEX* mix{};
        checked(client_->GetMixFormat(&mix), "reading the endpoint mix format");
        std::unique_ptr<WAVEFORMATEX, decltype(&CoTaskMemFree)> format(mix, CoTaskMemFree);
        format_.emplace(*format);
        const DWORD flags = renderLoopback ? AUDCLNT_STREAMFLAGS_LOOPBACK : 0;
        checked(client_->Initialize(AUDCLNT_SHAREMODE_SHARED, flags, 2500000, 0, format.get(), nullptr),
                "initializing shared WASAPI capture");
        checked(client_->GetService(IID_PPV_ARGS(capture_.GetAddressOf())), "acquiring WASAPI capture buffers");
    }

    void start() { checked(client_->Start(), "starting WASAPI capture"); }
    void stop() { checked(client_->Stop(), "stopping WASAPI capture"); }
    unsigned rate() const { return format_->rate; }
    unsigned channels() const { return format_->channels; }

    void drain() {
        UINT32 pending{};
        checked(capture_->GetNextPacketSize(&pending), "checking for WASAPI packets");
        while (pending) {
            BYTE* data{};
            UINT32 count{};
            DWORD flags{};
            UINT64 framePosition{}, qpc100ns{};
            const HRESULT result = capture_->GetBuffer(&data, &count, &flags, &framePosition, &qpc100ns);
            checked(result, "reading a WASAPI packet");
            if (count == 0) break;
            try {
                accept(data, count, flags, framePosition, qpc100ns);
            } catch (...) {
                capture_->ReleaseBuffer(count);
                throw;
            }
            checked(capture_->ReleaseBuffer(count), "releasing the WASAPI packet");
            checked(capture_->GetNextPacketSize(&pending), "checking for WASAPI packets");
        }
    }

    std::vector<Segment> segments;
    std::size_t frames{}, discontinuities{}, badTimestamps{};

private:
    void accept(const BYTE* data, UINT32 count, DWORD flags, UINT64 position, UINT64 qpc100ns) {
        const bool gap = (flags & AUDCLNT_BUFFERFLAGS_DATA_DISCONTINUITY) != 0;
        if (gap) ++discontinuities;
        if ((flags & AUDCLNT_BUFFERFLAGS_TIMESTAMP_ERROR) || qpc100ns == 0) {
            ++badTimestamps;
            broken_ = true;
            return;
        }
        const double time = qpc100ns * 1e-7;
        if (segments.empty() || broken_ || gap || segments.back().endPosition != position ||
            time <= segments.back().anchors.back().time) segments.emplace_back();
        broken_ = false;
        auto& segment = segments.back();
        segment.anchors.push_back({segment.mono.size(), time});
        segment.endPosition = position + count;
        frames += count;
        if (flags & AUDCLNT_BUFFERFLAGS_SILENT) {
            segment.mono.resize(segment.mono.size() + count, 0);
        } else {
            for (UINT32 i = 0; i < count; ++i, data += format_->align) {
                const float left = format_->sample(data);
                const float right = format_->channels > 1 ? format_->sample(data + format_->bytes) : left;
                segment.mono.push_back(0.5f * (left + right));
            }
        }
    }

    ComPtr<IAudioClient> client_;
    ComPtr<IAudioCaptureClient> capture_;
    std::optional<SampleFormat> format_;
    bool broken_{};
};

struct Trial { double enqueued; std::size_t ringFrames; };
struct Measurement { double latency; double correlation; };

std::optional<Measurement> measure(const EndpointCapture& capture, const std::vector<float>& probe, Trial trial) {
    std::optional<Measurement> best;
    for (const auto& segment : capture.segments) {
        const double rate = capture.rate();
        const auto frameAt = [&](double time) {
            const auto upper = std::upper_bound(segment.anchors.begin(), segment.anchors.end(), time,
                [](double wallTime, const Anchor& entry) { return wallTime < entry.time; });
            const auto& anchor = upper == segment.anchors.begin() ? *upper : *std::prev(upper);
            return anchor.sample + (time - anchor.time) * rate;
        };
        const double first = frameAt(trial.enqueued);
        const double last = frameAt(trial.enqueued + maximumLatency);
        if (last < 0 || first >= static_cast<double>(segment.mono.size())) continue;
        const auto match = kinetra::findPlaybackProbe(segment.mono, probe,
            static_cast<std::size_t>(std::max(0.0, std::floor(first))),
            static_cast<std::size_t>(std::ceil(last)), std::max(1u, capture.rate() / 8000));
        if (!match || (best && best->correlation >= match->correlation)) continue;
        const auto anchor = std::prev(std::upper_bound(segment.anchors.begin(), segment.anchors.end(), match->sample,
            [](std::size_t sample, const Anchor& entry) { return sample < entry.sample; }));
        const double time = anchor->time + static_cast<double>(match->sample - anchor->sample) / rate;
        const double latency = time - trial.enqueued;
        if (latency >= 0 && latency <= maximumLatency) best = Measurement{latency, match->correlation};
    }
    return best;
}

std::string utf8(const std::wstring& text) {
    if (text.empty()) return {};
    const int size = WideCharToMultiByte(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0, nullptr, nullptr);
    if (size <= 0) return {};
    std::string result(static_cast<std::size_t>(size), '\0');
    WideCharToMultiByte(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), result.data(), size, nullptr, nullptr);
    return result;
}

unsigned number(std::string_view value) {
    unsigned result{};
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size())
        throw std::invalid_argument("expected an unsigned integer argument");
    return result;
}

int run(int argc, char** argv) {
    unsigned device = WAVE_MAPPER, block = 512, queue = 1920, trials = 6;
    std::optional<unsigned> input;
    for (int i = 1; i < argc; ++i) {
        const std::string_view key = argv[i];
        if (key == "--help") {
            std::cout << "kinetra_latency [--devices] [--device default|ID] [--input ID] [--block FRAMES] [--queue FRAMES] [--trials N]\n"
                         "Measures WaveOut latency with quiet chirps. The default capture is the Windows render loopback.\n"
                         "Use --input only with a deliberate physical or virtual loopback to a listed input. No WAV is saved.\n";
            return 0;
        }
        if (key == "--devices") {
            std::cout << "Playback outputs (--device)\n";
            for (const auto& output : kinetra::desktop::audioDevices()) {
                if (output.id == WAVE_MAPPER) std::cout << "default";
                else std::cout << output.id;
                std::cout << "  " << utf8(output.name) << '\n';
            }
            std::cout << "\nCapture inputs (--input)\n";
            for (unsigned id = 0; id < waveInGetNumDevs(); ++id) {
                WAVEINCAPSW caps{};
                if (waveInGetDevCapsW(id, &caps, sizeof(caps)) == MMSYSERR_NOERROR)
                    std::cout << id << "  " << utf8(caps.szPname) << '\n';
            }
            return 0;
        }
        if (++i == argc) throw std::invalid_argument("missing option value");
        const std::string_view value = argv[i];
        if (key == "--device") device = value == "default" ? WAVE_MAPPER : number(value);
        else if (key == "--input") input = number(value);
        else if (key == "--block") block = number(value);
        else if (key == "--queue") queue = number(value);
        else if (key == "--trials") trials = number(value);
        else throw std::invalid_argument("unknown option " + std::string(key));
    }
    if (block < 128 || block > 2048 || queue < 128 || queue > 8192 || trials < 1 || trials > 32)
        throw std::invalid_argument("expected block 128 to 2048, queue 128 to 8192 and trials 1 to 32");
    if (input && *input >= waveInGetNumDevs()) throw std::invalid_argument("WaveIn input is unavailable; see --devices");

    device = resolveDevice(device);
    const ComApartment com;
    const Counter clock;
    EndpointCapture capture(endpointId(input.value_or(device), input.has_value()), !input);
    const auto signal = kinetra::playbackProbe(deviceRate);
    const auto reference = kinetra::playbackProbe(capture.rate());
    AudioQueue playback;
    std::vector<Trial> sent;
    sent.reserve(trials);
    std::size_t sample{}, next = firstProbe, chirp = signal.size();
    const auto fill = [&](unsigned target) {
        while (playback.size() < target) {
            if (sample == next && sent.size() < trials) {
                sent.push_back({clock.seconds(), playback.size()});
                next += probeInterval;
                chirp = 0;
            }
            const float value = chirp < signal.size() ? signal[chirp++] : 0;
            if (!playback.push({value, value})) throw std::runtime_error("unexpected playback queue overflow");
            ++sample;
        }
    };
    const unsigned buffers = kinetra::desktop::playbackBufferCount(block);
    fill(queue + buffers * block);
    capture.start();
    std::uint64_t underruns{}, queueDrains{};
    {
        const WavePlayer player(playback, device, block);
        const double deadline = clock.seconds() + static_cast<double>(firstProbe + trials * probeInterval) / deviceRate + 3;
        while (clock.seconds() < deadline) {
            capture.drain();
            fill(queue);
            if (sent.size() == trials && clock.seconds() - sent.back().enqueued > maximumLatency + 0.1) break;
            Sleep(1);
        }
        capture.drain();
        capture.stop();
        underruns = player.underruns();
        queueDrains = player.queueDrains();
    }

    std::cout << "wave_device=" << device << " capture_mode=" << (input ? "input_endpoint" : "render_loopback");
    if (input) std::cout << " input_device=" << *input;
    std::cout << " block_frames=" << block << " wave_buffers=" << buffers << " target_ring_frames=" << queue
              << " capture_rate_hz=" << capture.rate() << " capture_channels=" << capture.channels()
              << " timestamped_frames=" << capture.frames << " capture_segments=" << capture.segments.size()
              << " capture_discontinuities=" << capture.discontinuities
              << " timestamp_errors=" << capture.badTimestamps << " underrun_blocks=" << underruns
              << " device_queue_drains=" << queueDrains << '\n';
    std::vector<double> times;
    std::cout << std::fixed << std::setprecision(3);
    for (std::size_t i = 0; i < sent.size(); ++i) {
        std::cout << "trial=" << i + 1 << " ring_ahead_frames=" << sent[i].ringFrames;
        if (const auto result = measure(capture, reference, sent[i])) {
            times.push_back(result->latency * 1000);
            std::cout << " endpoint_ms=" << times.back() << " correlation=" << result->correlation << '\n';
        } else std::cout << " status=probe_not_detected\n";
    }
    std::cout << "detected=" << times.size() << " enqueued=" << sent.size() << " requested=" << trials;
    if (!times.empty()) {
        std::sort(times.begin(), times.end());
        const double median = 0.5 * (times[(times.size() - 1) / 2] + times[times.size() / 2]);
        std::cout << " min_ms=" << times.front() << " median_ms=" << median << " max_ms=" << times.back();
    }
    std::cout << '\n';
    return times.size() == trials ? 0 : 1;
}

} // namespace

int main(int argc, char** argv) {
    try { return run(argc, argv); }
    catch (const std::exception& cause) {
        std::cerr << "Kinetra latency: " << cause.what() << '\n';
        return 1;
    }
}
