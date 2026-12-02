#include <apm32/f4/gpio/pin_base.hpp>

#include <apm32/f4/core.hpp>

#include <emb/mmio.hpp>
#include <emb/panic.hpp>

#include <bit>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace apm32::f4::gpio {

detail::pin_base::pin_base(port p,
                           std::uint16_t pin_mask,
                           std::uint32_t mode_val,
                           std::uint32_t otype_val,
                           std::uint32_t speed_val,
                           std::uint32_t pupd_val,
                           std::optional<std::uint32_t> altfunc)
    : port_(p), pin_(pin_mask), regs_(ports[std::to_underlying(p)])
{
  using namespace emb::mmio;

  std::size_t const port_idx = std::to_underlying(port_);
  if (used_pins_[port_idx] & pin_) emb::panic();
  used_pins_[port_idx] |= std::uint16_t(pin_);

  if (!is_clock_enabled_[port_idx]) {
    read(RCM->AHB1CLKEN).set({unchecked, port_clock_bits_[port_idx]}).write();
    is_clock_enabled_[port_idx] = true;
  }

  auto const pin_num = static_cast<std::uint32_t>(std::countr_zero(pin_));
  auto const pin_num_x2 = pin_num * 2u;

  // configure alternate function (before setting mode)
  if (mode_val == mode::alternate && altfunc.has_value()) {
    std::uint32_t const alf_idx = pin_num / 8u;
    std::uint32_t const alf_pos = (pin_num % 8u) * 4u;
    auto const alf_mask = field_mask<uint32_t>{unchecked, 0xFu << alf_pos};
    read(regs_->ALF[alf_idx]).modify({unchecked, alf_mask, *altfunc}).write();
  }

  // MODE register (2 bits per pin)
  auto const mode_mask = field_mask<uint32_t>{unchecked, 0x3u << pin_num_x2};
  read(regs_->MODE).modify({unchecked, mode_mask, mode_val}).write();

  // OMODE register (1 bit per pin)
  auto const omode_mask = field_mask<uint32_t>{unchecked, 0x1u << pin_num};
  read(regs_->OMODE).modify({unchecked, omode_mask, otype_val}).write();

  // OSSEL register (2 bits per pin)
  auto const ossel_mask = field_mask<uint32_t>{unchecked, 0x3u << pin_num_x2};
  read(regs_->OSSEL).modify({unchecked, ossel_mask, speed_val}).write();

  // PUPD register (2 bits per pin)
  auto const pupd_mask = field_mask<uint32_t>{unchecked, 0x3u << pin_num_x2};
  read(regs_->PUPD).modify({unchecked, pupd_mask, pupd_val}).write();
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
