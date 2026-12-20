#pragma once

#include "kinetra/engine.hpp"

#include <array>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <vector>

namespace kinetra {

struct AudioStatePacket {
    EngineState engine;
    double tireExcitation{};
    double speed{};
};

// One physics producer and one audio consumer. Publishing small batches avoids
// waking or spinning the audio thread for each accepted CFD step. Every state
// is delivered in order, and the bounded queue applies backpressure if needed.
class AudioStateQueue {
public:
    static constexpr std::size_t batchSize = 64;
    static constexpr std::size_t batchCount = 64;
    using Batch = std::vector<AudioStatePacket>;

    AudioStateQueue() {
        pending_.reserve(batchSize);
        for (auto& batch : batches_) batch.reserve(batchSize);
    }

    bool push(const AudioStatePacket& packet) {
        if (closed_.load(std::memory_order_relaxed)) return false;
        pending_.push_back(packet);
        return pending_.size() < batchSize || flush();
    }

    // Called at the end of each physics chunk, including a partial batch.
    bool flush() {
        if (pending_.empty()) return !closed_.load(std::memory_order_relaxed);
        std::unique_lock lock(mutex_);
        if (size_ == batches_.size()) fullWaits_.fetch_add(1, std::memory_order_relaxed);
        space_.wait(lock, [&] { return closed_.load() || size_ < batches_.size(); });
        if (closed_.load()) return false;
        pending_.swap(batches_[tail_]);
        pending_.clear();
        tail_ = (tail_ + 1) % batches_.size();
        ++size_;
        if (size_ > highWater_.load(std::memory_order_relaxed)) highWater_.store(size_, std::memory_order_relaxed);
        lock.unlock();
        ready_.notify_one();
        return true;
    }

    // The consumer owns the returned storage until its next pop. Swapping the
    // preallocated vectors avoids copying a second time during consumption.
    bool pop(Batch& batch) {
        std::unique_lock lock(mutex_);
        ready_.wait(lock, [&] { return closed_.load() || size_ > 0; });
        if (size_ == 0) return false;
        batch.clear();
        batch.swap(batches_[head_]);
        head_ = (head_ + 1) % batches_.size();
        --size_;
        lock.unlock();
        space_.notify_one();
        return true;
    }

    void close() {
        {
            std::lock_guard lock(mutex_);
            closed_.store(true);
        }
        ready_.notify_all();
        space_.notify_all();
    }

    [[nodiscard]] std::uint64_t fullWaits() const { return fullWaits_.load(std::memory_order_relaxed); }
    [[nodiscard]] std::size_t highWater() const { return highWater_.load(std::memory_order_relaxed); }

private:
    std::array<Batch, batchCount> batches_;
    Batch pending_;
    std::mutex mutex_;
    std::condition_variable ready_, space_;
    std::size_t head_{}, tail_{}, size_{};
    std::atomic<bool> closed_{};
    std::atomic<std::uint64_t> fullWaits_{};
    std::atomic<std::size_t> highWater_{};
};

} // namespace kinetra
