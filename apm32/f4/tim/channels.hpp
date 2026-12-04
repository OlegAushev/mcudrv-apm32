#pragma once

#include <apm32/f4/tim.hpp>

#include <emb/meta.hpp>
#include <emb/mmio.hpp>

#include <cstddef>
#include <cstdint>
#include <tuple>

namespace apm32::f4::tim {

enum class channel_idx : unsigned {
  ch1,
  ch2,
  ch3,
  ch4
};

struct channel1 {
  static constexpr auto idx = channel_idx::ch1;

  static constexpr auto ctrl2_output_idle_state = TMR_CTRL2_OC1OIS;
  static constexpr auto ctrl2_output_n_idle_state = TMR_CTRL2_OC1NOIS;

  static constexpr auto ccm_reg = &registers::CCM1;
  static constexpr auto ccm_oc_preload_enable = TMR_CCM1_OC1PEN;
  static constexpr auto ccm_oc_mode_mask = TMR_CCM1_OC1MOD;

  static constexpr auto ccen_output_enable = TMR_CCEN_CC1EN;
  static constexpr auto ccen_output_polarity = TMR_CCEN_CC1POL;
  static constexpr auto ccen_output_n_enable = TMR_CCEN_CC1NEN;
  static constexpr auto ccen_output_n_polarity = TMR_CCEN_CC1NPOL;

  static constexpr auto cc_reg = &registers::CC1;

  static constexpr auto sts_capture_compare_flag = TMR_STS_CC1IFLG;
};

struct channel2 {
  static constexpr auto idx = channel_idx::ch2;

  static constexpr auto ctrl2_output_idle_state = TMR_CTRL2_OC2OIS;
  static constexpr auto ctrl2_output_n_idle_state = TMR_CTRL2_OC2NOIS;

  static constexpr auto ccm_reg = &registers::CCM1;
  static constexpr auto ccm_oc_preload_enable = TMR_CCM1_OC2PEN;
  static constexpr auto ccm_oc_mode_mask = TMR_CCM1_OC2MOD;

  static constexpr auto ccen_output_enable = TMR_CCEN_CC2EN;
  static constexpr auto ccen_output_polarity = TMR_CCEN_CC2POL;
  static constexpr auto ccen_output_n_enable = TMR_CCEN_CC2NEN;
  static constexpr auto ccen_output_n_polarity = TMR_CCEN_CC2NPOL;

  static constexpr auto cc_reg = &registers::CC2;

  static constexpr auto sts_capture_compare_flag = TMR_STS_CC2IFLG;
};

struct channel3 {
  static constexpr auto idx = channel_idx::ch3;

  static constexpr auto ctrl2_output_idle_state = TMR_CTRL2_OC3OIS;
  static constexpr auto ctrl2_output_n_idle_state = TMR_CTRL2_OC3NOIS;

  static constexpr auto ccm_reg = &registers::CCM2;
  static constexpr auto ccm_oc_preload_enable = TMR_CCM2_OC3PEN;
  static constexpr auto ccm_oc_mode_mask = TMR_CCM2_OC3MOD;

  static constexpr auto ccen_output_enable = TMR_CCEN_CC3EN;
  static constexpr auto ccen_output_polarity = TMR_CCEN_CC3POL;
  static constexpr auto ccen_output_n_enable = TMR_CCEN_CC3NEN;
  static constexpr auto ccen_output_n_polarity = TMR_CCEN_CC3NPOL;

  static constexpr auto cc_reg = &registers::CC3;

  static constexpr auto sts_capture_compare_flag = TMR_STS_CC3IFLG;
};

struct channel4 {
  static constexpr auto idx = channel_idx::ch4;

  static constexpr auto ctrl2_output_idle_state = TMR_CTRL2_OC4OIS;

  static constexpr auto ccm_reg = &registers::CCM2;
  static constexpr auto ccm_oc_preload_enable = TMR_CCM2_OC4PEN;
  static constexpr auto ccm_oc_mode_mask = TMR_CCM2_OC4MOD;

  static constexpr auto ccen_output_enable = TMR_CCEN_CC4EN;
  static constexpr auto ccen_output_polarity = TMR_CCEN_CC4POL;

  static constexpr auto cc_reg = &registers::CC4;

  static constexpr auto sts_capture_compare_flag = TMR_STS_CC4IFLG;
};

template<typename T>
concept timer_channel =
    emb::same_as_any<T, channel1, channel2, channel3, channel4>;

template<std::size_t I>
  requires(I < 4)
using channel_at =
    std::tuple_element_t<I, std::tuple<channel1, channel2, channel3, channel4>>;

enum class capture_filter : std::uint32_t {
  disabled,
  div1_n2,
  div1_n4,
  div1_n8,
  div2_n6,
  div2_n8,
  div4_n6,
  div4_n8,
  div8_n6,
  div8_n8,
  div16_n5,
  div16_n6,
  div16_n8,
  div32_n5,
  div32_n6,
  div32_n8,
};

template<timer_instance Tim, timer_channel Ch>
bool capture_compare_flag()
{
  return emb::mmio::test(Tim::regs.STS, Ch::sts_capture_compare_flag);
}

template<timer_instance Tim, timer_channel Ch>
void acknowledge_capture_compare()
{
  emb::mmio::clear_w0(Tim::regs.STS, Ch::sts_capture_compare_flag);
}

} // namespace apm32::f4::tim
