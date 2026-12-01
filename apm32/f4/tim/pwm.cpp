#include <apm32/f4/tim/pwm.hpp>

#include <apm32/f4/core.hpp>

#include <emb/mmio2.hpp>

#include <cstdint>

namespace apm32::f4::tim::pwm {

void detail::configure_bdt(registers& reg,
                           emb::units::hz_f32 clk_freq,
                           emb::chrono::nanoseconds_i32 const& deadtime,
                           clock_division clkdiv,
                           std::optional<break_pin_config> const& bk_pin)
{
  using emb::mmio2::unchecked;

  bool const break_enabled = bk_pin.has_value();
  bool const break_active_high =
      break_enabled && bk_pin->polarity != emb::gpio::polarity::active_low;
  auto const deadtime_setup = get_deadtime_setup(clk_freq, deadtime, clkdiv);

  emb::mmio2::register_update<std::uint32_t> const update{
      unchecked,
      {{TMR_BDT_RMOS, 1u},
       {TMR_BDT_IMOS, 1u},
       {TMR_BDT_LOCKCFG, 0u},
       {unchecked, TMR_BDT_DTS, deadtime_setup},
       {unchecked, TMR_BDT_BRKEN, break_enabled},
       {unchecked, TMR_BDT_BRKPOL, break_active_high},
       {TMR_BDT_AOEN, 0u}}};
  emb::mmio2::read(reg.BDT).modify(update).write();
}

} // namespace apm32::f4::tim::pwm
