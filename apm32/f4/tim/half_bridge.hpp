#pragma once

#include <apm32/f4/tim.hpp>
#include <apm32/f4/tim/channels.hpp>
#include <apm32/f4/tim/pwm.hpp>

#include <apm32/f4/gpio/alternate_pin.hpp>
#include <apm32/f4/nvic.hpp>

#include <emb/chrono.hpp>
#include <emb/math.hpp>
#include <emb/mmio.hpp>
#include <emb/units.hpp>

#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>

namespace apm32::f4::tim::pwm {

struct half_bridge_pwm_config {
  emb::units::hz_f32 frequency;
  emb::chrono::nanoseconds_i32 deadtime;
  clock_division clkdiv;
  std::optional<std::uint16_t> prescaler;
  nvic::irq_priority update_irq_priority;
  nvic::irq_priority break_irq_priority;
  std::optional<trigger_output> trgo;
};

template<std::size_t LegCount = 1>
struct half_bridge_config {
  half_bridge_pwm_config pwm;
  std::array<output_pin_config, LegCount> hi_pins;
  std::array<output_pin_config, LegCount> lo_pins;
  std::optional<break_pin_config> bk_pin;
};

namespace detail {

void configure_half_bridge_timebase(registers& reg,
                                    emb::units::hz_f32 clk_freq,
                                    half_bridge_pwm_config const& conf);

// PWM1 mode = 0b110
inline constexpr std::uint32_t oc_mode_pwm1 = 0b110u;

template<advanced_timer Tim, timer_channel Ch>
  requires(!std::same_as<Ch, channel4>)
void configure_half_bridge_channel()
{
  registers& reg = Tim::reg;

  switch (Ch::idx) {
  case channel_idx::ch1:
    emb::mmio::modify(reg.CCM1,
                      emb::mmio::bits<TMR_CCM1_OC1PEN>(1u),
                      emb::mmio::bits<TMR_CCM1_OC1MOD>(oc_mode_pwm1));
    emb::mmio::modify(reg.CCEN,
                      emb::mmio::bits<TMR_CCEN_CC1EN>(1u),
                      emb::mmio::bits<TMR_CCEN_CC1NEN>(1u),
                      emb::mmio::bits<TMR_CCEN_CC1POL>(0u),
                      emb::mmio::bits<TMR_CCEN_CC1NPOL>(0u));
    emb::mmio::modify(reg.CTRL2,
                      emb::mmio::bits<TMR_CTRL2_OC1OIS>(0u),
                      emb::mmio::bits<TMR_CTRL2_OC1NOIS>(0u));
    reg.CC1 = 0;
    break;
  case channel_idx::ch2:
    emb::mmio::modify(reg.CCM1,
                      emb::mmio::bits<TMR_CCM1_OC2PEN>(1u),
                      emb::mmio::bits<TMR_CCM1_OC2MOD>(oc_mode_pwm1));
    emb::mmio::modify(reg.CCEN,
                      emb::mmio::bits<TMR_CCEN_CC2EN>(1u),
                      emb::mmio::bits<TMR_CCEN_CC2NEN>(1u),
                      emb::mmio::bits<TMR_CCEN_CC2POL>(0u),
                      emb::mmio::bits<TMR_CCEN_CC2NPOL>(0u));
    emb::mmio::modify(reg.CTRL2,
                      emb::mmio::bits<TMR_CTRL2_OC2OIS>(0u),
                      emb::mmio::bits<TMR_CTRL2_OC2NOIS>(0u));
    reg.CC2 = 0;
    break;
  case channel_idx::ch3:
    emb::mmio::modify(reg.CCM2,
                      emb::mmio::bits<TMR_CCM2_OC3PEN>(1u),
                      emb::mmio::bits<TMR_CCM2_OC3MOD>(oc_mode_pwm1));
    emb::mmio::modify(reg.CCEN,
                      emb::mmio::bits<TMR_CCEN_CC3EN>(1u),
                      emb::mmio::bits<TMR_CCEN_CC3NEN>(1u),
                      emb::mmio::bits<TMR_CCEN_CC3POL>(0u),
                      emb::mmio::bits<TMR_CCEN_CC3NPOL>(0u));
    emb::mmio::modify(reg.CTRL2,
                      emb::mmio::bits<TMR_CTRL2_OC3OIS>(0u),
                      emb::mmio::bits<TMR_CTRL2_OC3NOIS>(0u));
    reg.CC3 = 0;
    break;
  case channel_idx::ch4: std::unreachable(); break;
  }
}

} // namespace detail

template<advanced_timer Tim, std::size_t LegCount = 1>
class half_bridge {
public:
  using instance = Tim;
  using counter_type = Tim::counter_type;
  using dutycycle_type = std::array<emb::unsigned_pu_f32, LegCount>;
private:
  static inline registers& reg = instance::reg;

  static constexpr nvic::irq_number const update_irqn_ = instance::update_irqn;

  static constexpr nvic::irq_number const break_irqn_ = instance::break_irqn;

  static inline std::array<std::uint32_t volatile*, 4> const ccr_regs =
      {&reg.CC1, &reg.CC2, &reg.CC3, &reg.CC4};

  emb::units::hz_f32 timebase_freq_;
  emb::units::hz_f32 min_freq_;
  emb::units::hz_f32 max_freq_;

  emb::units::sec_f32 period_;
  emb::units::sec_f32 deadtime_;

  std::array<std::optional<gpio::alternate_pin>, LegCount> hi_pins_;
  std::array<std::optional<gpio::alternate_pin>, LegCount> lo_pins_;
  std::optional<gpio::alternate_pin> bk_pin_;
public:
  half_bridge(half_bridge const&) = delete;
  half_bridge& operator=(half_bridge const&) = delete;
  half_bridge(half_bridge&&) = delete;
  half_bridge& operator=(half_bridge&&) = delete;

  half_bridge(half_bridge_config<LegCount> conf)
  {
    deadtime_ = emb::units::sec_f32{float(conf.pwm.deadtime.count()) / 1e9f};

    // use prescaler from config or calculate it from required pwm frequency
    if (!conf.pwm.prescaler.has_value()) {
      conf.pwm.prescaler = calculate_prescaler<instance>(conf.pwm.frequency,
                                                         counter_mode::updown);
    }

    timebase_freq_ = instance::template clock_frequency<emb::units::hz_f32>()
                   / static_cast<float>(conf.pwm.prescaler.value() + 1);

    min_freq_ =
        timebase_freq_ / (2.f * std::numeric_limits<counter_type>::max());
    max_freq_ = timebase_freq_ / 2.f;

    instance::enable_clock();

    detail::configure_half_bridge_timebase(
        reg,
        instance::template clock_frequency<emb::units::hz_f32>(),
        conf.pwm);

    period_ = 2.f * static_cast<float>(reg.AUTORLD) / timebase_freq_;

    if (conf.bk_pin.has_value()) {
      bk_pin_.emplace(
          detail::make_break_input_gpio_config<instance>(conf.bk_pin.value()));
    }
    detail::configure_bdt(
        reg,
        instance::template clock_frequency<emb::units::hz_f32>(),
        conf.pwm.deadtime,
        conf.pwm.clkdiv,
        conf.bk_pin);

    emb::unroll<LegCount>([&]<std::size_t I>() {
      detail::configure_half_bridge_channel<instance, tim::channel_at<I>>();
      hi_pins_[I].emplace(
          detail::make_output_gpio_config<instance>(conf.hi_pins[I]));
      lo_pins_[I].emplace(
          detail::make_output_gpio_config<instance>(conf.lo_pins[I]));
    });

    // Trigger output
    if (conf.pwm.trgo) {
      emb::mmio::write<TMR_CTRL2_MMSEL>(reg.CTRL2, *conf.pwm.trgo);
    }

    // Interrupt configuration
    emb::mmio::set<TMR_DIEN_UIEN>(reg.DIEN);
    set_irq_priority(update_irqn_, conf.pwm.update_irq_priority);
    if (bk_pin_) {
      emb::mmio::set<TMR_DIEN_BRKIEN>(reg.DIEN);
      set_irq_priority(break_irqn_, conf.pwm.break_irq_priority);
    }
  }

  emb::units::sec_f32 period() const
  {
    return period_;
  }

  emb::units::hz_f32 frequency() const
  {
    return 1.f / period_;
  }

  emb::units::sec_f32 deadtime() const
  {
    return deadtime_;
  }

  emb::units::hz_f32 min_frequency() const
  {
    return min_freq_;
  }

  emb::units::hz_f32 max_frequency() const
  {
    return max_freq_;
  }

  void set_frequency(emb::units::hz_f32 freq)
  {
    assert(freq >= min_freq_);
    assert(freq <= max_freq_);
    auto const arr = static_cast<std::uint32_t>((timebase_freq_ / freq) / 2);
    reg.AUTORLD = arr;
    period_ = 2.f * static_cast<float>(arr) / timebase_freq_;
  }

  void start_timer()
  {
    acknowledge_update<instance>();
    nvic::clear_pending_irq(update_irqn_);
    nvic::enable_irq(update_irqn_);
    if (bk_pin_) {
      // Leave any break latched before startup for the handler.
      nvic::enable_irq(break_irqn_);
    }
    enable_counter<instance>();
  }

  bool outputs_enabled() const
  {
    return emb::mmio::test<TMR_BDT_MOEN>(reg.BDT);
  }

  bool break_input_asserted() const
  {
    if (!bk_pin_) {
      return false;
    }
    return std::uint32_t(std::to_underlying(bk_pin_->read_level()))
        == emb::mmio::read<TMR_BDT_BRKPOL>(reg.BDT);
  }

  void enable_break_interrupt()
  {
    if (bk_pin_) {
      tim::enable_break_interrupt<instance>();
    }
  }

  void disable_break_interrupt()
  {
    tim::disable_break_interrupt<instance>();
  }

  [[nodiscard]] bool try_enable_outputs()
  {
    // Keep the ISR from acknowledging a break between the check and MOEN write.
    nvic::irq_guard guard;
    if (!break_input_asserted() && !break_flag<instance>()) {
      emb::mmio::set<TMR_BDT_MOEN>(reg.BDT);
      // Hardware can latch a pulse even while interrupts are masked.
      if (!break_flag<instance>()) return outputs_enabled();
    }
    disable_outputs();
    return false;
  }

  void disable_outputs()
  {
    emb::mmio::clear<TMR_BDT_MOEN>(reg.BDT);
  }

  count_direction timer_count_direction() const
  {
    return emb::mmio::test<TMR_CTRL1_CNTDIR>(reg.CTRL1) ? count_direction::down
                                                        : count_direction::up;
  }

  dutycycle_type dutycycle() const
  {
    dutycycle_type dutycycle;
    float const reload_val = static_cast<float>(reg.AUTORLD);
    emb::unroll<LegCount>([&]<std::size_t I>() {
      dutycycle[I] =
          emb::unsigned_pu_f32{static_cast<float>(*ccr_regs[I]) / reload_val};
    });
    return dutycycle;
  }

  void set_dutycycle(dutycycle_type const& dutycycle)
  {
    float const reload_val = static_cast<float>(reg.AUTORLD);
    emb::unroll<LegCount>([&]<std::size_t I>() {
      *ccr_regs[I] =
          static_cast<std::uint32_t>(dutycycle[I].value() * reload_val);
    });
  }
};

using full_bridge_config = half_bridge_config<2>;

template<typename Tim>
using full_bridge = half_bridge<Tim, 2>;

using three_phase_bridge_config = half_bridge_config<3>;

template<typename Tim>
using three_phase_bridge = half_bridge<Tim, 3>;

} // namespace apm32::f4::tim::pwm
