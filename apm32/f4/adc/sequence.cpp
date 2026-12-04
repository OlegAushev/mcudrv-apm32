#include <apm32/f4/adc.hpp>
#include <apm32/f4/adc/sequence.hpp>
#include <apm32/f4/chrono.hpp>

#include <emb/mmio.hpp>

#include <bit>
#include <cstdint>
#include <utility>

namespace apm32::f4::adc::detail {

void init_sequence(registers& regs, sequence_config const& conf)
{
  using emb::mmio::unchecked;

  detail::init_common();

  emb::mmio::read(regs.CTRL1)
      .clear(ADC_CTRL1_RESSEL | ADC_CTRL1_INJDISCEN) // 12-bit resolution
      .set(ADC_CTRL1_SCANEN)
      .modify({unchecked, ADC_CTRL1_INJGACEN, conf.auto_injected_conversion})
      .write();

  auto const reg_ext_trgsel = conf.regular_trigger.has_value()
                                ? conf.regular_trigger->event
                                : reg_trigger_event{0};

  auto const inj_ext_trgsel = conf.injected_trigger.has_value()
                                ? conf.injected_trigger->event
                                : inj_trigger_event{0};

  // Select the events now; enable() arms the triggers.
  emb::mmio::read(regs.CTRL2)
      .clear(ADC_CTRL2_REGEXTTRGEN | ADC_CTRL2_INJEXTTRGEN)
      .clear(ADC_CTRL2_DALIGNCFG | ADC_CTRL2_CONTCEN) // right aligned, single
      .modify({unchecked, ADC_CTRL2_REGEXTTRGSEL, reg_ext_trgsel})
      .modify({unchecked, ADC_CTRL2_INJGEXTTRGSEL, inj_ext_trgsel})
      .modify({unchecked, ADC_CTRL2_EOCSEL, conf.eoc_on_each_conversion})
      .set_or_clear(ADC_CTRL2_DMAEN | ADC_CTRL2_DMADISSEL, conf.dma_enabled)
      .write();

  // Sequence lengths encode count - 1; an empty sequence also writes zero.
  auto const regular_length = conf.regular_count ? conf.regular_count - 1u : 0u;
  emb::mmio::read(regs.REGSEQ1)
      .modify({unchecked, ADC_REGSEQ1_REGSEQLEN, regular_length})
      .write();
  auto const injected_length =
      conf.injected_count ? conf.injected_count - 1u : 0u;
  emb::mmio::read(regs.INJSEQ)
      .modify({unchecked, ADC_INJSEQ_INJSEQLEN, injected_length})
      .write();

  // Enable ADC
  emb::mmio::read(regs.CTRL2).set(ADC_CTRL2_ADCEN).write();
  chrono::high_resolution_clock::delay(powerup_time);

  // Clear status flags
  regs.STS = 0;

  // Interrupts configuration
  if (conf.injected_count > 0) {
    emb::mmio::read(regs.CTRL1).set(ADC_CTRL1_INJEOCIEN).write();
  }

  if (conf.regular_count > 0 && conf.eoc_on_each_conversion) {
    emb::mmio::read(regs.CTRL1).set(ADC_CTRL1_EOCIEN).write();
  }
}

} // namespace apm32::f4::adc::detail
