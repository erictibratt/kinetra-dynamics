#include "kinetra/audio_state_queue.hpp"

#include <future>
#include <iostream>
#include <stdexcept>
#include <thread>

using kinetra::AudioStatePacket;
using kinetra::AudioStateQueue;

namespace {

void check(bool valid, const char* message) {
    if (!valid) throw std::runtime_error(message);
}

void orderedBatches() {
    AudioStateQueue queue;
    constexpr int packets = 20003;
    bool produced = true;
    std::jthread producer([&] {
        for (int i = 0; i < packets && produced; ++i) {
            AudioStatePacket packet;
            packet.engine.time = i * 0.00001;
            packet.engine.omega = i;
            produced = queue.push(packet);
            if (i % 79 == 0) produced = produced && queue.flush();
        }
        produced = produced && queue.flush();
        queue.close();
    });
    AudioStateQueue::Batch batch;
    batch.reserve(AudioStateQueue::batchSize);
    int observed = 0;
    bool ordered = true;
    while (queue.pop(batch)) {
        for (const auto& packet : batch) {
            ordered &= packet.engine.time == observed * 0.00001 && packet.engine.omega == observed;
            ++observed;
        }
    }
    producer.join();
    check(produced && ordered && observed == packets, "audio batches lost or reordered accepted states");
}

void closeWhileEmpty() {
    AudioStateQueue queue;
    std::promise<bool> result;
    auto closed = result.get_future();
    std::jthread consumer([&] {
        AudioStateQueue::Batch batch;
        result.set_value(queue.pop(batch));
    });
    queue.close();
    consumer.join();
    check(!closed.get(), "closing an empty queue must release its consumer");
}

void closeWhileFull() {
    AudioStateQueue queue;
    AudioStatePacket packet;
    for (std::size_t i = 0; i < AudioStateQueue::batchCount * AudioStateQueue::batchSize; ++i)
        check(queue.push(packet), "unexpected premature queue closure");
    std::promise<bool> result;
    auto closed = result.get_future();
    std::jthread producer([&] {
        result.set_value(queue.push(packet) && queue.flush());
    });
    queue.close();
    producer.join();
    check(!closed.get(), "closing a full queue must release its producer");
}

} // namespace

int main() {
    try {
        orderedBatches();
        closeWhileEmpty();
        closeWhileFull();
        std::cout << "Audio state queue validation passed\n";
        return 0;
    } catch (const std::exception& cause) {
        std::cerr << cause.what() << '\n';
        return 1;
    }
}
