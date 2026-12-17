#include "go2_elrs/channel_mapping.hpp"

#include <gtest/gtest.h>

TEST(ChannelMapping, AppliesCenterAndDeadband)
{
  EXPECT_DOUBLE_EQ(go2_elrs::NormalizeAxis(992, 172, 992, 1811, 0.05, false), 0.0);
  EXPECT_DOUBLE_EQ(go2_elrs::NormalizeAxis(172, 172, 992, 1811, 0.0, false), -1.0);
  EXPECT_DOUBLE_EQ(go2_elrs::NormalizeAxis(1811, 172, 992, 1811, 0.0, true), -1.0);
  EXPECT_DOUBLE_EQ(go2_elrs::NormalizeAxis(1010, 172, 992, 1811, 0.05, false), 0.0);
}

TEST(ChannelMapping, MapsPotTravelToSpeedBounds)
{
  EXPECT_DOUBLE_EQ(go2_elrs::MapSpeedCap(172, 172, 1811, 0.1, 0.8), 0.1);
  EXPECT_NEAR(go2_elrs::MapSpeedCap(992, 172, 1811, 0.1, 0.8), 0.45, 3e-4);
  EXPECT_DOUBLE_EQ(go2_elrs::MapSpeedCap(2000, 172, 1811, 0.1, 0.8), 0.8);
}

TEST(ChannelMapping, ConvertsRawChannelsToRadioPwmUs)
{
  EXPECT_NEAR(go2_elrs::RawToPwmUs(172, 172, 992, 1811, 988, 1500, 2012), 988.0, 1e-9);
  EXPECT_NEAR(go2_elrs::RawToPwmUs(992, 172, 992, 1811, 988, 1500, 2012), 1500.0, 1e-9);
  EXPECT_NEAR(go2_elrs::RawToPwmUs(1811, 172, 992, 1811, 988, 1500, 2012), 2012.0, 1e-9);
}

TEST(ChannelMapping, OnlyHighSwitchPositionEnables)
{
  EXPECT_FALSE(go2_elrs::IsRemoteEnabled(1000, 1500));
  EXPECT_TRUE(go2_elrs::IsRemoteEnabled(1500, 1500));
  EXPECT_TRUE(go2_elrs::IsRemoteEnabled(1800, 1500));
}

TEST(ChannelMapping, MomentaryButtonEmitsOnlyPressEdgeAndRearmsOnRelease)
{
  go2_elrs::DebouncedMomentaryButton button;

  EXPECT_FALSE(button.Update(200, 400, 1500, 3));
  EXPECT_FALSE(button.Update(200, 400, 1500, 3));
  EXPECT_TRUE(button.Update(200, 400, 1500, 3));
  EXPECT_TRUE(button.IsPressed());

  EXPECT_FALSE(button.Update(200, 400, 1500, 3));
  EXPECT_FALSE(button.Update(200, 400, 1500, 3));
  EXPECT_FALSE(button.Update(1800, 400, 1500, 3));
  EXPECT_FALSE(button.Update(1800, 400, 1500, 3));
  EXPECT_FALSE(button.Update(1800, 400, 1500, 3));
  EXPECT_FALSE(button.IsPressed());
  EXPECT_FALSE(button.Update(200, 400, 1500, 3));
  EXPECT_FALSE(button.Update(200, 400, 1500, 3));
  EXPECT_TRUE(button.Update(200, 400, 1500, 3));
}

TEST(ChannelMapping, MomentaryButtonUsesHysteresisAndCanBeDisarmed)
{
  go2_elrs::DebouncedMomentaryButton button;
  EXPECT_TRUE(button.Update(200, 400, 1500, 1));
  EXPECT_FALSE(button.Update(1000, 400, 1500, 1));
  EXPECT_TRUE(button.IsPressed());
  EXPECT_FALSE(button.Update(1800, 400, 1500, 1));
  EXPECT_FALSE(button.IsPressed());

  button.Reset();
  EXPECT_FALSE(button.IsPressed());
  EXPECT_FALSE(button.Update(1000, 400, 1500, 1));
}

TEST(ChannelMapping, PostureGateIgnoresBootHeldButtonsAndSendsOneActionPerPress)
{
  go2_elrs::PostureActionGate gate;
  using go2_elrs::PostureAction;

  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(gate.Update(200, 1800, true, 400, 1500, 3), PostureAction::None);
  }
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(gate.Update(200, 200, true, 400, 1500, 3), PostureAction::None);
  }
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(gate.Update(1800, 1800, true, 400, 1500, 3), PostureAction::None);
  }
  EXPECT_TRUE(gate.IsArmed());
  EXPECT_EQ(gate.Update(200, 1800, true, 400, 1500, 3), PostureAction::None);
  EXPECT_EQ(gate.Update(200, 1800, true, 400, 1500, 3), PostureAction::None);
  EXPECT_EQ(gate.Update(200, 1800, true, 400, 1500, 3), PostureAction::StandUp);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(gate.Update(200, 1800, true, 400, 1500, 3), PostureAction::None);
  }

  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(gate.Update(1800, 1800, true, 400, 1500, 3), PostureAction::None);
  }
  EXPECT_EQ(gate.Update(1800, 200, true, 400, 1500, 3), PostureAction::None);
  EXPECT_EQ(gate.Update(1800, 200, true, 400, 1500, 3), PostureAction::None);
  EXPECT_EQ(gate.Update(1800, 200, true, 400, 1500, 3), PostureAction::StandDown);
}

TEST(ChannelMapping, PostureGateRequiresEnableAndReleaseAfterReset)
{
  go2_elrs::PostureActionGate gate;
  using go2_elrs::PostureAction;

  for (int i = 0; i < 3; ++i) {
    gate.Update(200, 200, true, 400, 1500, 3);
  }
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(gate.Update(200, 1800, false, 400, 1500, 3), PostureAction::None);
  }
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(gate.Update(200, 1800, true, 400, 1500, 3), PostureAction::None);
  }
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(gate.Update(1800, 1800, true, 400, 1500, 3), PostureAction::None);
  }
  EXPECT_EQ(gate.Update(1800, 200, true, 400, 1500, 3), PostureAction::None);
  EXPECT_EQ(gate.Update(1800, 200, true, 400, 1500, 3), PostureAction::None);
  EXPECT_EQ(gate.Update(1800, 200, true, 400, 1500, 3), PostureAction::StandDown);
}

TEST(ChannelMapping, PostureGateRejectsSimultaneousPresses)
{
  go2_elrs::PostureActionGate gate;
  using go2_elrs::PostureAction;

  for (int i = 0; i < 3; ++i) {
    gate.Update(1800, 1800, true, 400, 1500, 3);
  }
  EXPECT_EQ(gate.Update(200, 200, true, 400, 1500, 3), PostureAction::None);
  EXPECT_EQ(gate.Update(200, 200, true, 400, 1500, 3), PostureAction::None);
  EXPECT_EQ(gate.Update(200, 200, true, 400, 1500, 3), PostureAction::ConflictingPresses);
  EXPECT_EQ(gate.Update(200, 200, true, 400, 1500, 3), PostureAction::None);
}

TEST(ChannelMapping, HeadlightPositionChangesOnlyAfterDebounce)
{
  go2_elrs::DebouncedPosition gate;
  EXPECT_FALSE(gate.Update(false, 3));
  EXPECT_FALSE(gate.Update(true, 3));
  EXPECT_FALSE(gate.Update(true, 3));
  EXPECT_TRUE(gate.Update(true, 3));
  EXPECT_TRUE(gate.Position());
  EXPECT_FALSE(gate.Update(true, 3));
  EXPECT_FALSE(gate.Update(false, 3));
  EXPECT_FALSE(gate.Update(false, 3));
  EXPECT_TRUE(gate.Update(false, 3));
  EXPECT_FALSE(gate.Position());
}

TEST(ChannelMapping, HeadlightChannelMustNotConflictWithOtherControls)
{
  EXPECT_TRUE(go2_elrs::IsHeadlightChannelConfigurationValid(9, 5, 1, 2, 3, 6, 4, 7, 8));
  EXPECT_FALSE(go2_elrs::IsHeadlightChannelConfigurationValid(5, 5, 1, 2, 3, 6, 4, 7, 8));
  EXPECT_FALSE(go2_elrs::IsHeadlightChannelConfigurationValid(17, 5, 1, 2, 3, 6, 4, 7, 8));
}

TEST(ChannelMapping, HeadlightSwitchUsesPwmMicroseconds)
{
  EXPECT_FALSE(go2_elrs::IsHeadlightOn(172, 172, 992, 1811, 988, 1500, 2012, 1500));
  EXPECT_TRUE(go2_elrs::IsHeadlightOn(1811, 172, 992, 1811, 988, 1500, 2012, 1500));
}
