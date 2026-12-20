#include "xarm_controller/hardware/controller_switch_worker.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <vector>

using namespace std::chrono_literals;
using uf_robot_hardware::ControllerSwitchAction;
using uf_robot_hardware::ControllerSwitchWorker;

TEST(ControllerSwitchWorker, DispatchesOffCallerThreadAndStopsCleanly)
{
  std::promise<ControllerSwitchAction> got;
  std::atomic<int> calls{0};
  ControllerSwitchWorker worker;
  worker.start([&](ControllerSwitchAction action) {
    if (++calls == 1) {
      got.set_value(action);
    }
  });
  EXPECT_TRUE(worker.request(ControllerSwitchAction::DEACTIVATE));
  ASSERT_EQ(got.get_future().wait_for(2s), std::future_status::ready);
  worker.stop();
  worker.stop();
  EXPECT_FALSE(worker.request(ControllerSwitchAction::ACTIVATE));
  EXPECT_EQ(calls.load(), 1);
}

TEST(ControllerSwitchWorker, StopJoinsInFlightHandler)
{
  std::promise<void> entered;
  std::promise<void> release;
  auto gate = release.get_future().share();
  std::atomic<bool> finished{false};
  ControllerSwitchWorker worker;
  worker.start([&](ControllerSwitchAction) {
    entered.set_value();
    gate.wait();
    finished.store(true);
  });
  ASSERT_TRUE(worker.request(ControllerSwitchAction::ACTIVATE));
  ASSERT_EQ(entered.get_future().wait_for(2s), std::future_status::ready);
  auto stopper = std::async(std::launch::async, [&]() { worker.stop(); });
  EXPECT_EQ(stopper.wait_for(20ms), std::future_status::timeout);
  release.set_value();
  stopper.get();
  EXPECT_TRUE(finished.load());
}
