#include "go2_controller/posture_command_guard.hpp"

#include <gtest/gtest.h>

#include <chrono>

TEST(PostureCommandGuard, AllowsFirstCommandAndBlocksEitherDirectionForFiveSeconds)
{
  using namespace std::chrono_literals;
  using Clock = go2_controller::PostureCommandGuard::Clock;
  go2_controller::PostureCommandGuard guard;
  const auto start = Clock::time_point{};

  EXPECT_TRUE(guard.TryAcquire(start));
  EXPECT_FALSE(guard.TryAcquire(start + 4999ms));
  EXPECT_TRUE(guard.TryAcquire(start + 5s));
  EXPECT_FALSE(guard.TryAcquire(start + 9999ms));
  EXPECT_TRUE(guard.TryAcquire(start + 10s));
}
