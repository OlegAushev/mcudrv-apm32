#include <apm32/f4/gpio/pin_base.hpp>

#include <apm32/f4/core.hpp>

#include <emb/mmio2.hpp>
#include <emb/panic.hpp>

#include <bit>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace apm32::f4::gpio {

namespace {

void write_pin_field(std::uint32_t volatile& reg,
                     std::uint32_t low_mask,
                     std::uint32_t pos,
                     std::uint32_t value)
{
  using emb::mmio2::unchecked;
  emb::mmio2::field_mask<std::uint32_t> const mask{unchecked, low_mask << pos};
  // Pin configuration values (including raw AF numbers) use only the low bits.
  emb::mmio2::read(reg).modify({unchecked, mask, value & low_mask}).write();
}

} // namespace

detail::pin_base::pin_base(port p,
                           std::uint16_t pin_mask,
                           std::uint32_t mode_val,
                           std::uint32_t otype_val,
                           std::uint32_t speed_val,
                           std::uint32_t pupd_val,
                           std::optional<std::uint32_t> altfunc)
    : port_(p), pin_(pin_mask), regs_(ports[std::to_underlying(p)])
{
  std::size_t const port_idx = std::to_underlying(port_);
  if (used_pins_[port_idx] & pin_) emb::panic();
  used_pins_[port_idx] |= std::uint16_t(pin_);

  if (!is_clock_enabled_[port_idx]) {
    emb::mmio2::read(RCM->AHB1CLKEN)
        .set({emb::mmio2::unchecked, port_clock_bits_[port_idx]})
        .write();
    is_clock_enabled_[port_idx] = true;
  }

  auto const pin_no = static_cast<std::uint32_t>(std::countr_zero(pin_));
  auto const pin2 = pin_no * 2u;

  // configure alternate function (before setting mode)
  if (mode_val == mode::alternate && altfunc.has_value()) {
    std::uint32_t const alf_idx = pin_no / 8u;
    std::uint32_t const alf_pos = (pin_no % 8u) * 4u;
    write_pin_field(regs_->ALF[alf_idx], 0xFu, alf_pos, *altfunc);
  }

  // MODE register (2 bits per pin)
  write_pin_field(regs_->MODE, 0x3u, pin2, mode_val);

  // OMODE register (1 bit per pin)
  write_pin_field(regs_->OMODE, 0x1u, pin_no, otype_val);

  // OSSEL register (2 bits per pin)
  write_pin_field(regs_->OSSEL, 0x3u, pin2, speed_val);

  // PUPD register (2 bits per pin)
  write_pin_field(regs_->PUPD, 0x3u, pin2, pupd_val);
}

detail::pin_base::~pin_base()
{
  std::size_t const port_idx = std::to_underlying(port_);
  used_pins_[port_idx] &= ~std::uint16_t(pin_);
}

detail::pin_base::pin_base(input_pin_config const& conf)
    : pin_base(conf.port,
               std::to_underlying(conf.pin),
               mode::input,
               std::to_underlying(output_type::pushpull),
               std::to_underlying(speed::low),
               std::to_underlying(conf.pull))
{
}

detail::pin_base::pin_base(output_pin_config const& conf)
    : pin_base(conf.port,
               std::to_underlying(conf.pin),
               mode::output,
               std::to_underlying(conf.output_type),
               std::to_underlying(conf.speed),
               std::to_underlying(conf.pull))
{
}

detail::pin_base::pin_base(alternate_pin_config const& conf)
    : pin_base(conf.port,
               std::to_underlying(conf.pin),
               mode::alternate,
               std::to_underlying(conf.output_type),
               std::to_underlying(conf.speed),
               std::to_underlying(conf.pull),
               conf.altfunc)
{
}

detail::pin_base::pin_base(analog_pin_config const& conf)
    : pin_base(conf.port,
               std::to_underlying(conf.pin),
               mode::analog,
               std::to_underlying(output_type::pushpull),
               std::to_underlying(speed::low),
               std::to_underlying(pull::none))
{
}

} // namespace apm32::f4::gpio
