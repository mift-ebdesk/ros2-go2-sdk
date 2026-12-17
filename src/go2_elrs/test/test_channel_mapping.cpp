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
