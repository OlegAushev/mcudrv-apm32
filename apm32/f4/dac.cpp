#if 0
#include <apm32/f4/dac.hpp>

#include <emb/mmio2.hpp>

#include <cstdint>

namespace apm32::f4::dac {

peripheral::peripheral(peripheral_id id)
    : peripheral_type(id),
      id_(id),
      regs_(peripherals[std::to_underlying(id)]) {
  enable_clock(id_);
}

std::unique_ptr<gpio::analog_pin> peripheral::configure_channel(
    channel ch,
    pin_config const& pinconf,
    channel_config chconf
) {
  auto pin = std::make_unique<gpio::analog_pin>(
      gpio::analog_pin_config{.port = pinconf.port, .pin = pinconf.pin}
  );

  std::uint32_t const offset = std::to_underlying(ch);

  // configure channel: buffer disable, trigger selection, trigger enable
  std::uint32_t ctrl_val = 0;
  if (chconf.output_buffer_disable) {
    ctrl_val |= (1u << 1);    // BUFFDCHx
  }
  if (chconf.trigger_enable) {
    ctrl_val |= (1u << 2);    // TRGENCHx
    ctrl_val |= (chconf.trigger_selection & 0x7u) << 3;  // TRGSELCHx
  }

  // clear the 14 control bits for this channel and set new values
  using emb::mmio2::unchecked;
  emb::mmio2::field_mask<std::uint32_t> const ch_mask{
      unchecked, 0x3FFFu << offset};
  emb::mmio2::read(regs_->CTRL).modify({unchecked, ch_mask, ctrl_val}).write();

  // enable channel (ENCHx)
  emb::mmio2::read(regs_->CTRL).set({unchecked, 1u << offset}).write();

  return pin;
}

void peripheral::enable_clock(peripheral_id id) {
  auto dac_idx = std::to_underlying(id);
  if (is_clock_enabled_[dac_idx]) {
    return;
  }

  emb::mmio2::read(RCM->APB1CLKEN)
      .set({emb::mmio2::unchecked, detail::clock_bits[dac_idx]})
      .write();
  is_clock_enabled_[dac_idx] = true;
}

} // namespace apm32::f4::dac
#endif
