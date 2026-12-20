#include "win_audio.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#include <algorithm>
#include <chrono>
#include <mutex>
#include <thread>

namespace kinetra::desktop {

std::vector<AudioDevice> audioDevices() {
    std::vector<AudioDevice> result{{WAVE_MAPPER,L"System default"}};
    for(unsigned i=0;i<waveOutGetNumDevs();++i) {
        WAVEOUTCAPSW caps{};
        if(waveOutGetDevCapsW(i,&caps,sizeof(caps))==MMSYSERR_NOERROR) result.push_back({i,caps.szPname});
    }
    return result;
}

struct WavePlayer::Impl {
    struct Buffer { WAVEHDR header{}; std::vector<std::int16_t> pcm; };
    HWAVEOUT wave{};
    HANDLE event{};
    AudioQueue& source;
    std::vector<Buffer> buffers;
    int block{};
    std::atomic<std::uint64_t> missedBlocks{};
    std::atomic<std::uint64_t> drainedQueues{};
    std::shared_ptr<AudioPlaybackClock> clock;
    mutable std::mutex statsMutex;
    std::uint64_t latencySamples{}, latencyFramesTotal{};
    std::size_t latencyFramesMin{}, latencyFramesMax{};
    std::jthread worker;

    Impl(AudioQueue& ring,int frames,std::shared_ptr<AudioPlaybackClock> playbackClock)
        :source(ring),buffers(playbackBufferCount(frames)),block(frames),clock(std::move(playbackClock)) {}
    ~Impl() {
        worker.request_stop();
        if(event) SetEvent(event);
        if(worker.joinable()) worker.join();
        if(wave) {
            waveOutReset(wave);
            for(auto& buffer:buffers) {
                if(buffer.header.dwFlags&WHDR_PREPARED) waveOutUnprepareHeader(wave,&buffer.header,sizeof(WAVEHDR));
            }
            waveOutClose(wave);
        }
        if(event) CloseHandle(event);
    }

    void start(unsigned device) {
        event=CreateEventW(nullptr,FALSE,FALSE,nullptr);
        const WAVEFORMATEX format{WAVE_FORMAT_PCM,2,deviceRate,deviceRate*4,4,16,0};
        if(!event||waveOutOpen(&wave,device,&format,reinterpret_cast<DWORD_PTR>(event),0,CALLBACK_EVENT)!=MMSYSERR_NOERROR)
            throw std::runtime_error("could not open a 48 kHz stereo output device");
        for(auto& buffer:buffers) {
            buffer.pcm.resize(static_cast<std::size_t>(block*2));
            buffer.header.lpData=reinterpret_cast<LPSTR>(buffer.pcm.data());
            buffer.header.dwBufferLength=static_cast<DWORD>(buffer.pcm.size()*sizeof(std::int16_t));
            if(waveOutPrepareHeader(wave,&buffer.header,sizeof(WAVEHDR))!=MMSYSERR_NOERROR)
                throw std::runtime_error("could not prepare audio buffers");
        }
        worker=std::jthread([this](std::stop_token stop){play(stop);});
    }

    void play(std::stop_token stop) {
        SetThreadPriority(GetCurrentThread(),THREAD_PRIORITY_HIGHEST);
        using Clock = std::chrono::steady_clock;
        auto lastSubmission = Clock::now();
        float left=0,right=0,gain=0;
        bool submitted=false;
        while(!stop.stop_requested()) {
            if(submitted&&std::none_of(buffers.begin(),buffers.end(),[](const Buffer& buffer) {
                return (buffer.header.dwFlags&WHDR_INQUEUE)!=0;
            })) ++drainedQueues;
            for(auto& buffer:buffers) {
                if(buffer.header.dwFlags&WHDR_INQUEUE) continue;
                unsigned missingFrames=0;
                for(int i=0;i<block;++i) {
                    AudioFrame frame;
                    if(source.pop(frame)) {
                        gain=std::min(1.0f,gain+0.018f);
                        left=frame.left*gain;
                        right=frame.right*gain;
                    } else {
                        left*=0.97f;
                        right*=0.97f;
                        gain=0;
                        ++missingFrames;
                    }
                    buffer.pcm[2*i]=pcm16(left);
                    buffer.pcm[2*i+1]=pcm16(right);
                }
                if(missingFrames) {
                    ++missedBlocks;
                    if(clock) clock->concealedFrames.fetch_add(missingFrames, std::memory_order_release);
                }
                if(waveOutWrite(wave,&buffer.header,sizeof(WAVEHDR))!=MMSYSERR_NOERROR) {
                    ++missedBlocks;
                    if(clock) clock->failed.store(true);
                    return;
                }
                if(clock) clock->submittedFrames.fetch_add(block, std::memory_order_release);
                lastSubmission=Clock::now();
                submitted=true;
            }
            // A stalled device clock would otherwise stop a paced simulation.
            if(clock && submitted && Clock::now()-lastSubmission>std::chrono::milliseconds(500)) {
                clock->failed.store(true);
                return;
            }
            if(submitted) {
                const auto frames=block*buffers.size()+source.size();
                std::lock_guard lock(statsMutex);
                latencyFramesMin=latencySamples?std::min(latencyFramesMin,frames):frames;
                latencyFramesMax=std::max(latencyFramesMax,frames);
                latencyFramesTotal+=frames;
                ++latencySamples;
            }
            WaitForSingleObject(event,40);
        }
    }
};

WavePlayer::WavePlayer(AudioQueue& source,unsigned device,int blockFrames,
                       std::shared_ptr<AudioPlaybackClock> clock) {
    if(blockFrames<128||blockFrames>2048) throw std::invalid_argument("audio block size out of range");
    impl_=std::make_unique<Impl>(source,blockFrames,std::move(clock));
    impl_->start(device);
}
WavePlayer::~WavePlayer()=default;
std::uint64_t WavePlayer::underruns() const { return impl_->missedBlocks.load(std::memory_order_relaxed); }
std::uint64_t WavePlayer::queueDrains() const { return impl_->drainedQueues.load(std::memory_order_relaxed); }
double WavePlayer::latencyMs() const { return (impl_->block*impl_->buffers.size()+impl_->source.size())*1000.0/deviceRate; }
AudioLatencyStats WavePlayer::latencyStats() const {
    std::lock_guard lock(impl_->statsMutex);
    if(!impl_->latencySamples) return {};
    constexpr double scale=1000.0/deviceRate;
    return {static_cast<double>(impl_->latencyFramesTotal)/impl_->latencySamples*scale,
            impl_->latencyFramesMin*scale,impl_->latencyFramesMax*scale};
}

} // namespace kinetra::desktop
