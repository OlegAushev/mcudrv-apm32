#include <apm32/f4/adc.hpp>
#include <apm32/f4/adc/sequence.hpp>
#include <apm32/f4/chrono.hpp>

#include <emb/mmio2.hpp>

#include <bit>
#include <cstdint>
#include <utility>

namespace apm32::f4::adc::detail {

namespace {

emb::mmio2::register_update<std::uint32_t>
truncated_field(emb::mmio2::field_mask<std::uint32_t> mask, std::uint32_t value)
{
  auto const low_mask = mask.value() >> std::countr_zero(mask.value());
  return {emb::mmio2::unchecked, mask, value & low_mask};
}

} // namespace

void init_sequence(registers& reg, sequence_config const& conf)
{
  using emb::mmio2::unchecked;

  detail::init_common();

  emb::mmio2::read(reg.CTRL1)
      .clear(ADC_CTRL1_RESSEL | ADC_CTRL1_INJDISCEN) // 12-bit resolution
      .set(ADC_CTRL1_SCANEN)
      .modify({unchecked, ADC_CTRL1_INJGACEN, conf.auto_injected_conversion})
      .write();

  std::uint32_t reg_ext_trgsel = 0;
  if (conf.regular_trigger.has_value()) {
    reg_ext_trgsel = std::to_underlying(conf.regular_trigger->event);
  }

  std::uint32_t inj_ext_trgsel = 0;
  if (conf.injected_trigger.has_value()) {
    inj_ext_trgsel = std::to_underlying(conf.injected_trigger->event);
  }

  // Select the events now; enable() arms the triggers.
  emb::mmio2::read(reg.CTRL2)
      .clear(ADC_CTRL2_REGEXTTRGEN | ADC_CTRL2_INJEXTTRGEN)
      .clear(ADC_CTRL2_DALIGNCFG | ADC_CTRL2_CONTCEN) // right aligned, single
      .modify(truncated_field(ADC_CTRL2_REGEXTTRGSEL, reg_ext_trgsel))
      .modify(truncated_field(ADC_CTRL2_INJGEXTTRGSEL, inj_ext_trgsel))
      .modify({unchecked, ADC_CTRL2_EOCSEL, conf.eoc_on_each_conversion})
      .set_or_clear(ADC_CTRL2_DMAEN | ADC_CTRL2_DMADISSEL, conf.dma_enabled)
      .write();

  // Sequence lengths encode count - 1; an empty sequence also writes zero.
  auto const regular_length = conf.regular_count ? conf.regular_count - 1u : 0u;
  emb::mmio2::read(reg.REGSEQ1)
      .modify(truncated_field(ADC_REGSEQ1_REGSEQLEN, regular_length))
      .write();
  auto const injected_length =
      conf.injected_count ? conf.injected_count - 1u : 0u;
  emb::mmio2::read(reg.INJSEQ)
      .modify(truncated_field(ADC_INJSEQ_INJSEQLEN, injected_length))
      .write();

  // Enable ADC
  emb::mmio2::read(reg.CTRL2).set(ADC_CTRL2_ADCEN).write();
  chrono::high_resolution_clock::delay(powerup_time);

  // Clear status flags
  reg.STS = 0;

  // Interrupts configuration
  if (conf.injected_count > 0) {
    emb::mmio2::read(reg.CTRL1).set(ADC_CTRL1_INJEOCIEN).write();
  }

  if (conf.regular_count > 0 && conf.eoc_on_each_conversion) {
    emb::mmio2::read(reg.CTRL1).set(ADC_CTRL1_EOCIEN).write();
  }
}

} // namespace apm32::f4::adc::detail
