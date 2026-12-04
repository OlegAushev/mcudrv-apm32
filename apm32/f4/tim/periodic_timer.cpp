#include <apm32/f4/tim/periodic_timer.hpp>

#include <apm32/f4/core.hpp>

#include <emb/mmio.hpp>
#include <emb/panic.hpp>

#include <cstdint>

namespace apm32::f4::tim {

void detail::configure_timebase(registers& regs,
                                emb::units::hz_f32 clk_freq,
                                periodic_timer_config const& conf,
                                std::uint32_t counter_max)
{
  if (!conf.prescaler.has_value()) emb::panic();

  auto const timebase_freq =
      clk_freq / static_cast<float>(conf.prescaler.value() + 1);

  std::uint32_t const period =
      std::uint32_t(timebase_freq / conf.frequency) - 1;
  if (period > counter_max) emb::panic();

  // Up counting, edge-aligned, clock division by 1.
  emb::mmio::read(regs.CTRL1)
      .clear(TMR_CTRL1_CNTDIR | TMR_CTRL1_CAMSEL | TMR_CTRL1_CLKDIV)
      .write();
  regs.AUTORLD = period;
  regs.PSC = conf.prescaler.value();
  regs.REPCNT = 0;
  regs.CEG = TMR_CEG_UEG;
  emb::mmio::read(regs.CTRL1).set(TMR_CTRL1_ARPEN).write();
}

} // namespace apm32::f4::tim
