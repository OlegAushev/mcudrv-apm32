#include <apm32/f4/tim/hall_interface.hpp>

#include <emb/mmio.hpp>

namespace apm32::f4::tim::hall {

void detail::configure_timebase(registers& regs,
                                detail::timebase_config const& cfg)
{
  emb::mmio::read(regs.CTRL1)
      .clear(TMR_CTRL1_CNTDIR | TMR_CTRL1_CAMSEL)
      .modify(
          {emb::mmio::unchecked, TMR_CTRL1_CLKDIV, cfg.filter_clock_division})
      .write();
  regs.AUTORLD = cfg.counter_max;
  regs.PSC = cfg.counter_prescaler;

  regs.CEG = TMR_CEG_UEG;

  // TI1SEL = 1: XOR of CH1, CH2, CH3 inputs
  emb::mmio::read(regs.CTRL2).set(TMR_CTRL2_TI1SEL).write();

  // Slave mode: trigger = TI1 Edge Detector, mode = Reset
  emb::mmio::read(regs.SMCTRL)
      .modify({{TMR_SMCTRL_TRGSEL, 0b100u}, {TMR_SMCTRL_SMFSEL, 0b100u}})
      .write();
}

void detail::configure_channel(registers& regs, capture_filter filter)
{
  // IC1: direct TI, leave the input prescaler unchanged
  emb::mmio::read(regs.CCM1)
      .modify({TMR_CCM1_CC1SEL, 0b01u})
      .modify({emb::mmio::unchecked, TMR_CCM1_IC1F, filter})
      .write();
  // polarity = both edges: CC1POL=1, CC1NPOL=1
  emb::mmio::read(regs.CCEN)
      .set(TMR_CCEN_CC1EN | TMR_CCEN_CC1POL | TMR_CCEN_CC1NPOL)
      .write();
}

} // namespace apm32::f4::tim::hall
