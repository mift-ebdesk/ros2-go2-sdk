#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace go2_elrs
{

struct CrsfChannels
{
  std::array<std::uint16_t, 16> values{};
};

class CrsfDecoder
{
public:
  using ChannelsCallback = std::function<void(const CrsfChannels &)>;

  void Feed(const std::uint8_t * data, std::size_t size, const ChannelsCallback & callback);
  void Reset();
  static std::uint8_t Crc8DvbS2(const std::uint8_t * data, std::size_t size);

private:
  bool DecodeChannels(const std::uint8_t * frame, std::size_t frame_size, CrsfChannels & channels) const;
  std::vector<std::uint8_t> buffer_;
};

}  // namespace go2_elrs
