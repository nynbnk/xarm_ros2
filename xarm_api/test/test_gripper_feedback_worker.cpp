#include "xarm_api/gripper_feedback_worker.h"
#include <gtest/gtest.h>
#include <atomic>
#include <future>

using namespace std::chrono_literals;
using xarm_api::GripperFeedbackWorker;

TEST(GripperFeedback, StopWakesSleepingPublisher) {
    std::promise<void> read;
    std::atomic<int> published{0};
    GripperFeedbackWorker worker;
    worker.start([&](int *) { read.set_value(); return 0; },
                 [&](int) { ++published; }, 30s);
    ASSERT_EQ(read.get_future().wait_for(2s), std::future_status::ready);
    worker.stop();
    worker.stop();
    EXPECT_EQ(published.load(), 0);
}

TEST(GripperFeedback, JoinBeforeRelease) {
    std::promise<void> entered, release;
    auto gate = release.get_future().share();
    std::atomic<int> last{0};
    GripperFeedbackWorker worker;
    worker.start([](int *p) { *p=840; return 0; },
                 [&](int pos) {
                     if (!last.exchange(pos)) entered.set_value();
                     gate.wait();
                 }, 1ms);
    auto state = entered.get_future().wait_for(2s);
    auto done = std::async(std::launch::async, [&] { worker.stop(); });
    EXPECT_EQ(done.wait_for(20ms), std::future_status::timeout);
    release.set_value();
    done.get();
    EXPECT_EQ(state, std::future_status::ready);
    EXPECT_EQ(last.load(), 840);
}

TEST(GripperFeedback, FailedReadAndImmediateDestruction) {
    std::atomic<int> calls{0};
    for (int i=0; i<100; ++i) {
        GripperFeedbackWorker worker;
        worker.start([](int *) { return -1; }, [&](int) { ++calls; });
    }
    EXPECT_EQ(calls.load(), 0);
}
