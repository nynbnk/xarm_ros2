#ifndef UF_ROBOT_HARDWARE_CONTROLLER_SWITCH_WORKER_H_
#define UF_ROBOT_HARDWARE_CONTROLLER_SWITCH_WORKER_H_

#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace uf_robot_hardware
{
    enum class ControllerSwitchAction
    {
        NONE = 0,
        DEACTIVATE,
        ACTIVATE
    };

    // Runs controller_manager list/switch service calls off the real-time
    // control loop so write() never blocks waiting for controller_manager to
    // answer while its own update thread is stalled.
    class ControllerSwitchWorker
    {
    public:
        ControllerSwitchWorker() = default;
        ~ControllerSwitchWorker() { stop(); }

        ControllerSwitchWorker(const ControllerSwitchWorker &) = delete;
        ControllerSwitchWorker & operator=(const ControllerSwitchWorker &) = delete;

        template<class Handler>
        void start(Handler handler)
        {
            std::lock_guard<std::mutex> owner(owner_);
            if (worker_.joinable()) {
                return;
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stopping_ = false;
                pending_ = ControllerSwitchAction::NONE;
                busy_.store(false, std::memory_order_release);
            }
            handler_ = std::move(handler);
            worker_ = std::thread([this]() {
                std::unique_lock<std::mutex> lock(mutex_);
                for (;;) {
                    cv_.wait(lock, [this]() {
                        return stopping_ || pending_ != ControllerSwitchAction::NONE;
                    });
                    if (stopping_ && pending_ == ControllerSwitchAction::NONE) {
                        break;
                    }
                    if (stopping_) {
                        pending_ = ControllerSwitchAction::NONE;
                        break;
                    }
                    const ControllerSwitchAction action = pending_;
                    pending_ = ControllerSwitchAction::NONE;
                    busy_.store(true, std::memory_order_release);
                    lock.unlock();
                    handler_(action);
                    lock.lock();
                    busy_.store(false, std::memory_order_release);
                }
            });
        }

        // Non-blocking submit safe to call from the real-time write() loop.
        // Returns true if queued, false if stopped, busy with the same action,
        // or mutex contended.
        bool request(ControllerSwitchAction action)
        {
            if (action == ControllerSwitchAction::NONE) {
                return false;
            }
            std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
            if (!lock.owns_lock() || stopping_) {
                return false;
            }
            if (pending_ == action) {
                return false;
            }
            pending_ = action;
            lock.unlock();
            cv_.notify_one();
            return true;
        }

        bool busy() const { return busy_.load(std::memory_order_acquire); }

        void stop()
        {
            std::lock_guard<std::mutex> owner(owner_);
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stopping_ = true;
                pending_ = ControllerSwitchAction::NONE;
            }
            cv_.notify_all();
            if (worker_.joinable()) {
                worker_.join();
            }
            handler_ = nullptr;
            busy_.store(false, std::memory_order_release);
        }

    private:
        std::mutex owner_;
        std::mutex mutex_;
        std::condition_variable cv_;
        bool stopping_ = false;
        ControllerSwitchAction pending_ = ControllerSwitchAction::NONE;
        std::atomic<bool> busy_{false};
        std::function<void(ControllerSwitchAction)> handler_;
        std::thread worker_;
    };
}  // namespace uf_robot_hardware

#endif  // UF_ROBOT_HARDWARE_CONTROLLER_SWITCH_WORKER_H_
