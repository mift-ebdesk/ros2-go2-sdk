#include "go2_controller/stop_on_shutdown_policy.hpp"

#include <gtest/gtest.h>

TEST(StopOnShutdownPolicy, ZeroVelocityDoesNotRequestStop)
{
  go2_controller::StopOnShutdownPolicy policy;
  policy.NoteVelocity(0.0, 0.0, 0.0);
  EXPECT_FALSE(policy.motion_commanded());
  EXPECT_FALSE(policy.ConsumeStopRequest());
}

TEST(StopOnShutdownPolicy, LinearMotionRequestsStopExactlyOnce)
{
  go2_controller::StopOnShutdownPolicy policy;
  policy.NoteVelocity(0.3, 0.0, 0.0);
  EXPECT_TRUE(policy.motion_commanded());
  EXPECT_TRUE(policy.ConsumeStopRequest());
  EXPECT_FALSE(policy.ConsumeStopRequest());
}

TEST(StopOnShutdownPolicy, YawOnlyMotionRequestsStop)
{
  go2_controller::StopOnShutdownPolicy policy;
  policy.NoteVelocity(0.0, 0.0, 0.4);
  EXPECT_TRUE(policy.motion_commanded());
  EXPECT_TRUE(policy.ConsumeStopRequest());
}

TEST(StopOnShutdownPolicy, LateralMotionRequestsStop)
{
  go2_controller::StopOnShutdownPolicy policy;
  policy.NoteVelocity(0.0, 0.2, 0.0);
  EXPECT_TRUE(policy.ConsumeStopRequest());
}

TEST(StopOnShutdownPolicy, MotionBelowToleranceIsIgnored)
{
  go2_controller::StopOnShutdownPolicy policy(0.01);
  policy.NoteVelocity(0.005, -0.005, 0.005);
  EXPECT_FALSE(policy.motion_commanded());
  EXPECT_FALSE(policy.ConsumeStopRequest());
}

TEST(StopOnShutdownPolicy, StopToZeroClearsPendingStopRequest)
{
  go2_controller::StopOnShutdownPolicy policy;
  policy.NoteVelocity(0.5, 0.0, 0.0);
  policy.NoteVelocity(0.0, 0.0, 0.0);
  EXPECT_FALSE(policy.motion_commanded());
  EXPECT_FALSE(policy.ConsumeStopRequest());
}

TEST(StopOnShutdownPolicy, NewMotionReArmsStopRequest)
{
  go2_controller::StopOnShutdownPolicy policy;
  policy.NoteVelocity(0.5, 0.0, 0.0);
  EXPECT_TRUE(policy.ConsumeStopRequest());
  policy.NoteVelocity(-0.5, 0.0, 0.0);
  EXPECT_TRUE(policy.motion_commanded());
  EXPECT_TRUE(policy.ConsumeStopRequest());
}
