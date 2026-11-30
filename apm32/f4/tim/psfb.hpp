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

struct psfb_pwm_config {
  emb::units::hz_f32 frequency;
  emb::chrono::nanoseconds_i32 deadtime;
  clock_division clkdiv;
  std::optional<std::uint16_t> prescaler;
  nvic::irq_priority update_irq_priority;
  nvic::irq_priority break_irq_priority;
  std::optional<trigger_output> trgo;
};

struct psfb_config {
  psfb_pwm_config pwm;
  std::array<output_pin_config, 2> hi_pins;
  std::array<output_pin_config, 2> lo_pins;
  std::optional<break_pin_config> bk_pin;
};

namespace detail {

void configure_psfb_timebase(registers& reg,
                             emb::units::hz_f32 clk_freq,
                             psfb_pwm_config const& conf);

// Force inactive level = 0b100, Toggle mode = 0b011
inline constexpr std::uint32_t oc_mode_force_inactive = 0b100u;
inline constexpr std::uint32_t oc_mode_toggle = 0b011u;

template<advanced_timer Tim, timer_channel Ch>
  requires(emb::same_as_any<Ch, channel1, channel2>)
void configure_psfb_channel()
{
  registers& reg = Tim::reg;

  switch (Ch::idx) {
  case channel_idx::ch1:
    // force inactive level before configuration
    emb::mmio::modify(reg.CCM1,
                      emb::mmio::bits<TMR_CCM1_OC1PEN>(1u),
                      emb::mmio::bits<TMR_CCM1_OC1MOD>(oc_mode_force_inactive));
    emb::mmio::modify(reg.CCM1,
                      emb::mmio::bits<TMR_CCM1_OC1MOD>(oc_mode_toggle));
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
                      emb::mmio::bits<TMR_CCM1_OC2MOD>(oc_mode_force_inactive));
    emb::mmio::modify(reg.CCM1,
                      emb::mmio::bits<TMR_CCM1_OC2MOD>(oc_mode_toggle));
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
  case channel_idx::ch3: std::unreachable(); break;
  case channel_idx::ch4: std::unreachable(); break;
  }
}

} // namespace detail

template<advanced_timer Tim>
class psfb {
public:
  using instance = Tim;
  using counter_type = Tim::counter_type;
  static constexpr std::size_t LegCount = 2;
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
  emb::unsigned_pu_f32 overlap_{0};

  std::array<std::optional<gpio::alternate_pin>, LegCount> hi_pins_;
  std::array<std::optional<gpio::alternate_pin>, LegCount> lo_pins_;
  std::optional<gpio::alternate_pin> bk_pin_;
public:
  psfb(psfb const&) = delete;
  psfb& operator=(psfb const&) = delete;
  psfb(psfb&&) = delete;
  psfb& operator=(psfb&&) = delete;

  psfb(psfb_config cfg)
  {
    period_ = 1.f / cfg.pwm.frequency;
    deadtime_ = emb::units::sec_f32{float(cfg.pwm.deadtime.count()) / 1e9f};

    if (!cfg.pwm.prescaler.has_value()) {
      cfg.pwm.prescaler =
          calculate_prescaler<instance>(cfg.pwm.frequency, counter_mode::up);
    }

    timebase_freq_ = instance::template clock_frequency<emb::units::hz_f32>()
                   / static_cast<float>(cfg.pwm.prescaler.value() + 1);

    min_freq_ = timebase_freq_ / (std::numeric_limits<counter_type>::max() + 1);
    max_freq_ = timebase_freq_;

    instance::enable_clock();

    detail::configure_psfb_timebase(
        reg,
        instance::template clock_frequency<emb::units::hz_f32>(),
        cfg.pwm);

    if (cfg.bk_pin.has_value()) {
      bk_pin_.emplace(
          detail::make_break_input_gpio_config<instance>(cfg.bk_pin.value()));
    }
    detail::configure_bdt(
        reg,
        instance::template clock_frequency<emb::units::hz_f32>(),
        cfg.pwm.deadtime,
        cfg.pwm.clkdiv,
        cfg.bk_pin);

    emb::unroll<LegCount>([&]<std::size_t I>() {
      detail::configure_psfb_channel<instance, tim::channel_at<I>>();
      hi_pins_[I].emplace(
          detail::make_output_gpio_config<instance>(cfg.hi_pins[I]));
      lo_pins_[I].emplace(
          detail::make_output_gpio_config<instance>(cfg.lo_pins[I]));
    });

    // Trigger output
    if (cfg.pwm.trgo) {
      emb::mmio::write<TMR_CTRL2_MMSEL>(reg.CTRL2, *cfg.pwm.trgo);
    }

    // Interrupt configuration
    emb::mmio::set<TMR_DIEN_UIEN>(reg.DIEN);
    set_irq_priority(update_irqn_, cfg.pwm.update_irq_priority);
    if (bk_pin_) {
      emb::mmio::set<TMR_DIEN_BRKIEN>(reg.DIEN);
      set_irq_priority(break_irqn_, cfg.pwm.break_irq_priority);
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
    reg.AUTORLD = std::uint32_t(timebase_freq_ / (2 * freq)) - 1;
    set_overlap(overlap_);
    period_ = 1.f / freq;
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
    if (bk_pin_) tim::enable_break_interrupt<instance>();
  }

  void disable_break_interrupt()
  {
    tim::disable_break_interrupt<instance>();
  }

  [[nodiscard]] bool try_enable_outputs()
  {
    // Do not let the ISR acknowledge a break between the check and MOEN.
    nvic::irq_guard guard;
    if (!break_input_asserted() && !break_flag<instance>()) {
      emb::mmio::set<TMR_BDT_MOEN>(reg.BDT);
      // Interrupt masking does not prevent the timer from latching a pulse.
      if (!break_flag<instance>()) return outputs_enabled();
    }
    disable_outputs();
    return false;
  }

  void disable_outputs()
  {
    emb::mmio::clear<TMR_BDT_MOEN>(reg.BDT);
  }

  // Legacy output API: with BKIN configured, start() acknowledges a break
  // before enabling outputs and stop() masks the break interrupt.
  bool active() const
  {
    return outputs_enabled();
  }

  bool bad() const
  {
    return break_input_asserted();
  }

  void start()
  {
    if (bk_pin_) {
      acknowledge_break<instance>();
      emb::mmio::set<TMR_DIEN_BRKIEN>(reg.DIEN);
    }
    emb::mmio::set<TMR_BDT_MOEN>(reg.BDT);
  }

  void stop()
  {
    emb::mmio::clear<TMR_BDT_MOEN>(reg.BDT);
    if (bk_pin_) {
      emb::mmio::clear<TMR_DIEN_BRKIEN>(reg.DIEN);
    }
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

  void set_overlap(emb::unsigned_pu_f32 overlap)
  {
    auto arr_v = reg.AUTORLD;
    auto mn = min_ccr_v();
    auto mx = max_ccr_v(arr_v);

    auto ccr2_v =
        std::clamp(mx - counter_type(overlap.value() * float(mx - mn)), mn, mx);

    reg.CC1 = mx;
    reg.CC2 = ccr2_v;
    overlap_ = overlap;
  }

  // Start counting at zero overlap without changing MOEN.
  void start_timer()
  {
    acknowledge_update<instance>();
    nvic::clear_pending_irq(update_irqn_);
    nvic::enable_irq(update_irqn_);
    if (bk_pin_) {
      // Leave both the latched break and its pending IRQ for the handler.
      nvic::enable_irq(break_irqn_);
    }

    overlap_ = emb::unsigned_pu_f32{0};
    auto arr_v = reg.AUTORLD;
    reg.CC1 = max_ccr_v(arr_v);
    reg.CC2 = max_ccr_v(arr_v);

    enable_counter<instance>();
  }
private:
  static std::uint32_t min_ccr_v()
  {
    return 1;
  }

  static std::uint32_t max_ccr_v(std::uint32_t arr_value)
  {
    return arr_value - 1;
  }
};

} // namespace apm32::f4::tim::pwm
