#include <apm32/f4/tim/psfb.hpp>

#include <apm32/f4/core.hpp>

#include <emb/mmio.hpp>
#include <emb/panic.hpp>

#include <cstdint>

namespace apm32::f4::tim::pwm {

void detail::configure_psfb_timebase(registers& regs,
                                     emb::units::hz_f32 clk_freq,
                                     psfb_pwm_config const& conf)
{
  if (!conf.prescaler.has_value()) emb::panic();

  auto const timebase_freq = clk_freq / float(conf.prescaler.value() + 1);

  std::uint32_t const period =
      std::uint32_t(timebase_freq / (2 * conf.frequency)) - 1;
  if (period > UINT16_MAX) emb::panic();

  emb::mmio::read(regs.CTRL1)
      .clear(TMR_CTRL1_CNTDIR | TMR_CTRL1_CAMSEL) // edge-aligned, up counting
      .modify({emb::mmio::unchecked, TMR_CTRL1_CLKDIV, conf.clkdiv})
      .write();
  regs.AUTORLD = period;
  regs.PSC = conf.prescaler.value();
  regs.REPCNT = 0;
  regs.CEG = TMR_CEG_UEG;
  emb::mmio::read(regs.CTRL1).set(TMR_CTRL1_ARPEN).write();
}

} // namespace apm32::f4::tim::pwm
