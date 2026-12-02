#include <apm32/f4/adc.hpp>

#include <emb/mmio2.hpp>

namespace apm32::f4::adc::detail {

void init_common()
{
  static bool initialized = false;
  if (initialized) {
    return;
  }
  initialized = true;

  constexpr auto prescaler_field =
      detail::prescaler_to_field(clock_prescaler());

  emb::mmio2::read(ADC123_COMMON->CCTRL)
      .modify({{ADC_CCTRL_ADCMSEL, 0u}, // independent mode
               {ADC_CCTRL_ADCPRE, prescaler_field},
               {ADC_CCTRL_DMAMODEDISSEL, 0u},
               {ADC_CCTRL_SMPDEL2, 0u}}) // 5 cycles delay
      .write();
}

} // namespace apm32::f4::adc::detail
