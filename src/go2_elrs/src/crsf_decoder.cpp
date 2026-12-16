#include "go2_elrs/crsf_decoder.hpp"

#include <algorithm>

namespace go2_elrs
{
namespace
{
constexpr std::uint8_t kRcChannelsPacked = 0x16;
constexpr std::size_t kMinimumLength = 2;
constexpr std::size_t kMaximumLength = 62;
constexpr std::size_t kChannelsPayloadBytes = 22;

bool IsKnownAddress(std::uint8_t address)
{
  return address == 0x00 || address == 0xC0 || address == 0xC8 ||
         address == 0xEA || address == 0xEC || address == 0xEE;
}
}

std::uint8_t CrsfDecoder::Crc8DvbS2(const std::uint8_t * data, std::size_t size)
{
  std::uint8_t crc = 0;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80U) != 0U
          ? static_cast<std::uint8_t>((crc << 1U) ^ 0xD5U)
          : static_cast<std::uint8_t>(crc << 1U);
    }
  }
  return crc;
}

void CrsfDecoder::Feed(
  const std::uint8_t * data, std::size_t size, const ChannelsCallback & callback)
{
  buffer_.insert(buffer_.end(), data, data + size);

  while (buffer_.size() >= 2) {
    if (!IsKnownAddress(buffer_[0])) {
      buffer_.erase(buffer_.begin());
      continue;
    }
    const std::size_t length = buffer_[1];
    if (length < kMinimumLength || length > kMaximumLength) {
      buffer_.erase(buffer_.begin());
      continue;
    }

    const std::size_t frame_size = length + 2;
    if (buffer_.size() < frame_size) {
      break;
    }

    const std::uint8_t * frame = buffer_.data();
    const std::uint8_t expected_crc = frame[frame_size - 1];
    const std::uint8_t actual_crc = Crc8DvbS2(frame + 2, length - 1);
    if (actual_crc != expected_crc) {
      buffer_.erase(buffer_.begin());
      continue;
    }

    if (frame[2] == kRcChannelsPacked) {
      CrsfChannels channels;
      if (DecodeChannels(frame, frame_size, channels)) {
        callback(channels);
      }
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(frame_size));
  }
}

void CrsfDecoder::Reset()
{
  buffer_.clear();
}

bool CrsfDecoder::DecodeChannels(
  const std::uint8_t * frame, std::size_t frame_size, CrsfChannels & channels) const
{
  if (frame_size != kChannelsPayloadBytes + 4 || frame[1] != 24) {
    return false;
  }

  const std::uint8_t * payload = frame + 3;
  std::uint32_t accumulator = 0;
  unsigned int bits_in_accumulator = 0;
  std::size_t payload_index = 0;

  for (std::size_t channel = 0; channel < channels.values.size(); ++channel) {
    while (bits_in_accumulator < 11) {
      accumulator |= static_cast<std::uint32_t>(payload[payload_index++]) << bits_in_accumulator;
      bits_in_accumulator += 8;
    }
    channels.values[channel] = static_cast<std::uint16_t>(accumulator & 0x07FFU);
    accumulator >>= 11U;
    bits_in_accumulator -= 11;
  }
  return true;
}

}  // namespace go2_elrs
