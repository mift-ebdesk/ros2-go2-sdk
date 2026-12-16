#include "go2_elrs/crsf_decoder.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

namespace
{
std::vector<std::uint8_t> MakeChannelsFrame(const std::array<std::uint16_t, 16> & channels)
{
  std::vector<std::uint8_t> frame(26, 0);
  frame[0] = 0xC8;
  frame[1] = 24;
  frame[2] = 0x16;
  for (std::size_t channel = 0; channel < channels.size(); ++channel) {
    for (std::size_t bit = 0; bit < 11; ++bit) {
      if ((channels[channel] & (1U << bit)) != 0U) {
        const std::size_t payload_bit = channel * 11 + bit;
        frame[3 + payload_bit / 8] |= static_cast<std::uint8_t>(1U << (payload_bit % 8));
      }
    }
  }
  frame.back() = go2_elrs::CrsfDecoder::Crc8DvbS2(frame.data() + 2, 23);
  return frame;
}
}

TEST(CrsfDecoder, DecodesChannelsAcrossPartialReads)
{
  std::array<std::uint16_t, 16> expected{};
  for (std::size_t i = 0; i < expected.size(); ++i) {
    expected[i] = static_cast<std::uint16_t>(172 + i * 75);
  }
  const auto frame = MakeChannelsFrame(expected);
  go2_elrs::CrsfDecoder decoder;
  bool received = false;

  decoder.Feed(frame.data(), 7, [&received, &expected](const go2_elrs::CrsfChannels & channels) {
    received = true;
    EXPECT_EQ(channels.values, expected);
  });
  EXPECT_FALSE(received);
  decoder.Feed(frame.data() + 7, frame.size() - 7, [&received, &expected](const go2_elrs::CrsfChannels & channels) {
    received = true;
    EXPECT_EQ(channels.values, expected);
  });
  EXPECT_TRUE(received);
}

TEST(CrsfDecoder, UsesCrc8DvbS2PolynomialAndCheckValue)
{
  constexpr std::array<std::uint8_t, 9> input{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(go2_elrs::CrsfDecoder::Crc8DvbS2(input.data(), input.size()), 0xBC);
}

TEST(CrsfDecoder, RejectsBadCrcAndResynchronizes)
{
  std::array<std::uint16_t, 16> expected{};
  expected.fill(992);
  auto bad_frame = MakeChannelsFrame(expected);
  bad_frame.back() ^= 0xFF;
  const auto valid_frame = MakeChannelsFrame(expected);
  bad_frame.insert(bad_frame.end(), valid_frame.begin(), valid_frame.end());

  go2_elrs::CrsfDecoder decoder;
  int received_count = 0;
  decoder.Feed(bad_frame.data(), bad_frame.size(), [&received_count](const go2_elrs::CrsfChannels &) {
    ++received_count;
  });
  EXPECT_EQ(received_count, 1);
}
