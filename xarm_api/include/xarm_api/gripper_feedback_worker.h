#pragma once

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace xarm_api {
// Publishes the cached opening until the first action takes over.
// No callback may still hold the driver when stop() returns.
class GripperFeedbackWorker {
public:
    ~GripperFeedbackWorker() { stop(); }

    template<class Read, class Publish>
    void start(Read read, Publish publish,
               std::chrono::milliseconds interval = std::chrono::milliseconds(500)) {
        std::lock_guard<std::mutex> owner(owner_);
        if (stopped_ || worker_.joinable()) return;
        worker_ = std::thread([this, read, publish, interval]() {
            int opening = 0;
            if (read(&opening) != 0) return;
            std::unique_lock<std::mutex> lock(mutex_);
            while (!wake_.wait_for(lock, interval, [this] { return stopped_; })) {
                lock.unlock();
                publish(opening);
                lock.lock();
            }
        });
    }

    void stop() {
        std::lock_guard<std::mutex> owner(owner_);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
        }
        wake_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

private:
    std::mutex owner_, mutex_;
    std::condition_variable wake_;
    bool stopped_ = false;
    std::thread worker_;
};
}
