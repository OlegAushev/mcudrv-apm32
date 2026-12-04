#include <apm32/f4/tim/half_bridge.hpp>

#include <apm32/f4/core.hpp>

#include <emb/mmio.hpp>
#include <emb/panic.hpp>

#include <cstdint>

namespace apm32::f4::tim::pwm {

void detail::configure_half_bridge_timebase(registers& regs,
                                            emb::units::hz_f32 clk_freq,
                                            half_bridge_pwm_config const& conf)
{
  if (!conf.prescaler.has_value()) emb::panic();

  auto const timebase_freq =
      clk_freq / static_cast<float>(conf.prescaler.value() + 1);

  std::uint32_t const period =
      static_cast<std::uint32_t>((timebase_freq / conf.frequency) / 2);
  if (period > UINT16_MAX) emb::panic();

  emb::mmio::read(regs.CTRL1)
      .clear(TMR_CTRL1_CNTDIR)
      .modify({TMR_CTRL1_CAMSEL, 0b11u}) // center-aligned mode 3
      .modify({emb::mmio::unchecked, TMR_CTRL1_CLKDIV, conf.clkdiv})
      .write();
  regs.AUTORLD = period;
  regs.PSC = conf.prescaler.value();
  regs.REPCNT = 0;
  regs.CEG = TMR_CEG_UEG;
  emb::mmio::read(regs.CTRL1).set(TMR_CTRL1_ARPEN).write();
}

} // namespace apm32::f4::tim::pwm
