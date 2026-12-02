#pragma once

#include <apm32/device.hpp>

#include <emb/mmio.hpp>

#include <cstddef>
#include <cstdint>

namespace apm32::f4::crc {

inline void init()
{
  emb::mmio::read(RCM->AHB1CLKEN).set(RCM_AHB1CLKEN_CRCEN).write();
}

inline std::uint32_t calc_crc32(std::uint8_t const* buf, std::size_t len)
{
  emb::mmio::write(CRC->CTRL, {CRC_CTRL_RST, 1});
  for (auto i = 0uz; i < len; ++i) {
    CRC->DATA = buf[i];
  }
  return CRC->DATA;
}

} // namespace apm32::f4::crc
