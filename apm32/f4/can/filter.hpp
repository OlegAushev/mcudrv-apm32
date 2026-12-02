#pragma once

#include <apm32/f4/can.hpp>

#include <emb/can/frame.hpp>
#include <emb/mmio2.hpp>

#include <cstddef>
#include <cstdint>

namespace apm32::f4::can {

enum class filter_scale : std::uint32_t { _16bit, _32bit };

enum class filter_mode : std::uint32_t { mask, list };

struct filter_32_mask {
  emb::can::format_t format;
  emb::can::id_t id;
  emb::can::id_t mask;
};

struct filter_32_list {
  emb::can::format_t format;
  emb::can::id_t id1;
  emb::can::id_t id2;
};

struct filter_16_mask {
  std::uint16_t id1;
  std::uint16_t mask1;
  std::uint16_t id2;
  std::uint16_t mask2;
};

struct filter_16_list {
  std::uint16_t id1;
  std::uint16_t id2;
  std::uint16_t id3;
  std::uint16_t id4;
};

struct filter_init_session {
  filter_init_session()
  {
    emb::mmio2::read(can1::reg.FCTRL).set(CAN_FCTRL_FINITEN).write();
  }

  ~filter_init_session()
  {
    emb::mmio2::read(can1::reg.FCTRL).clear(CAN_FCTRL_FINITEN).write();
  }
};

inline void setup_filter_bank(filter_scale scale,
                              filter_mode mode,
                              rx_fifo fifo,
                              std::size_t filter_idx,
                              std::uint32_t bank1,
                              std::uint32_t bank2)
{
  registers& reg = can1::reg;

  emb::mmio2::mask<std::uint32_t> const filter_bit{emb::mmio2::unchecked,
                                                   1u << filter_idx};

  filter_init_session fg;

  // deactivate filter
  emb::mmio2::read(reg.FACT).clear(filter_bit).write();

  emb::mmio2::read(reg.FSCFG)
      .set_or_clear(filter_bit, scale == filter_scale::_32bit)
      .write();
  emb::mmio2::read(reg.FMCFG)
      .set_or_clear(filter_bit, mode == filter_mode::list)
      .write();
  emb::mmio2::read(reg.FFASS)
      .set_or_clear(filter_bit, fifo == rx_fifo::_1)
      .write();

  reg.sFilterRegister[filter_idx].FBANK1 = bank1;
  reg.sFilterRegister[filter_idx].FBANK2 = bank2;

  // activate filter
  emb::mmio2::read(reg.FACT).set(filter_bit).write();
}

namespace detail {

constexpr std::uint32_t encode_32bit_id(emb::can::format_t fmt,
                                        emb::can::id_t id)
{
  if (fmt == emb::can::format_t::standard) {
    return (id & 0x7FFu) << 21;
  }
  constexpr std::uint32_t ide_bit = 1u << 2;
  return (id & 0x1FFFFFFFu) << 3 | ide_bit;
}

constexpr std::uint32_t encode_32bit_mask(emb::can::format_t fmt,
                                          emb::can::id_t mask)
{
  constexpr std::uint32_t rtr_bit = 1u << 1; // accept data frames only
  constexpr std::uint32_t ide_bit = 1u << 2;
  if (fmt == emb::can::format_t::standard) {
    return (mask & 0x7FFu) << 21 | ide_bit | rtr_bit;
  }
  return (mask & 0x1FFFFFFFu) << 3 | ide_bit | rtr_bit;
}

constexpr std::uint32_t encode_16bit_id(emb::can::id_t id)
{
  return (id & 0x7FFu) << 5;
}

constexpr std::uint32_t encode_16bit_mask(emb::can::id_t id)
{
  constexpr std::uint32_t rtr_bit = 1u << 4; // accept data frames only
  constexpr std::uint32_t ide_bit = 1u << 3;
  return (id & 0x7FFu) << 5 | ide_bit | rtr_bit;
}

} // namespace detail

} // namespace apm32::f4::can
