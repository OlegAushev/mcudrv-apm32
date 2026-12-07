#pragma once

#include <apm32/f4/pwm.hpp>

#include <apm32/f4/gpio/alternate_pin.hpp>
#include <apm32/f4/nvic.hpp>
#include <apm32/f4/tim.hpp>
#include <apm32/f4/tim/channels.hpp>

#include <emb/chrono.hpp>
#include <emb/math.hpp>
#include <emb/meta.hpp>
#include <emb/mmio.hpp>
#include <emb/units.hpp>

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <ranges>
#include <utility>

namespace apm32::f4::pwm {

enum class psfb2_leading_leg : uint32_t {
  a,
  b
};

struct psfb2_config {
  psfb2_leading_leg leading_leg;
  emb::units::hz_f32 frequency;
  emb::chrono::nanoseconds_i32 deadtime;
  tim::clock_division clock_division;
  std::optional<std::uint16_t> prescaler;
  std::array<leg_config, 2> legs; // TIM1 CH2/CH2N, then TIM8 CH1/CH1N
  std::array<std::optional<break_pin_config>, 2> break_inputs;
  nvic::irq_priority update_irq_priority;
  nvic::irq_priority break_irq_priority;
  // Phase of the TIM1_CC4 rising edge in master periods (0 to 1).
  std::optional<emb::unsigned_pu_f32> trigger_phase{};
};

class psfb2 {
public:
  using master = tim::tim1;
  using slave = tim::tim8;
  using counter_type = master::counter_type;
private:
  static constexpr nvic::irq_number update_irqn_ = master::update_irqn;
  static constexpr nvic::irq_number master_break_irqn_ = master::break_irqn;
  static constexpr nvic::irq_number slave_break_irqn_ = slave::break_irqn;

  emb::units::sec_f32 period_;
  emb::units::sec_f32 deadtime_;
  emb::unsigned_pu_f32 overlap_{0};

  psfb2_leading_leg leading_leg_;
  std::uint32_t half_period_ticks_;

  std::optional<detail::leg_outputs> master_out_;
  std::optional<detail::leg_outputs> slave_out_;
  std::optional<gpio::alternate_pin> master_bkin_;
  std::optional<gpio::alternate_pin> slave_bkin_;
public:
  psfb2(psfb2 const&) = delete;
  psfb2& operator=(psfb2 const&) = delete;
  psfb2(psfb2&&) = delete;
  psfb2& operator=(psfb2&&) = delete;

  psfb2(psfb2_config cfg)
  {
    leading_leg_ = cfg.leading_leg;
    deadtime_ = emb::units::sec_f32{float(cfg.deadtime.count()) / 1e9f};

    // use prescaler from config or calculate it from required pwm frequency
    if (!cfg.prescaler.has_value()) {
      cfg.prescaler = tim::calculate_prescaler<master>(cfg.frequency,
                                                       tim::counter_mode::up);
    }

    auto const counter_freq = master::clock_frequency<emb::units::hz_f32>()
                            / static_cast<float>(cfg.prescaler.value() + 1);

    master::enable_clock();
    slave::enable_clock();

    float const half_period = 0.5f * (counter_freq / cfg.frequency);
    half_period_ticks_ = static_cast<uint32_t>(half_period + 0.5f);
    period_ = (2u * half_period_ticks_) / counter_freq;
    auto const master_period = 2 * half_period_ticks_ - 1;

    if (master_period > std::numeric_limits<counter_type>::max()) emb::panic();

    emb::mmio::read(master::regs.CTRL1)
        .clear(TMR_CTRL1_CNTDIR | TMR_CTRL1_CAMSEL) // edge-aligned, up counting
        .modify({emb::mmio::unchecked, TMR_CTRL1_CLKDIV, cfg.clock_division})
        .write();

    emb::mmio::read(slave::regs.CTRL1)
        .clear(TMR_CTRL1_CNTDIR | TMR_CTRL1_CAMSEL) // edge-aligned, up counting
        .modify({emb::mmio::unchecked, TMR_CTRL1_CLKDIV, cfg.clock_division})
        .write();

    master::regs.AUTORLD = master_period;
    slave::regs.AUTORLD = std::numeric_limits<counter_type>::max();

    master::regs.PSC = cfg.prescaler.value();
    slave::regs.PSC = cfg.prescaler.value();

    master::regs.REPCNT = 0;
    slave::regs.REPCNT = 0;

    emb::mmio::read(master::regs.CTRL1).set(TMR_CTRL1_ARPEN).write();
    emb::mmio::read(slave::regs.CTRL1).set(TMR_CTRL1_ARPEN).write();

    if (cfg.break_inputs[0].has_value()) {
      master_bkin_.emplace(
          detail::make_break_input_gpio_config(*cfg.break_inputs[0],
                                               master::gpio_altfunc));
    }
    if (cfg.break_inputs[1].has_value()) {
      slave_bkin_.emplace(
          detail::make_break_input_gpio_config(*cfg.break_inputs[1],
                                               slave::gpio_altfunc));
    }

    detail::configure_bdt(master::regs,
                          master::clock_frequency<emb::units::hz_f32>(),
                          cfg.deadtime,
                          cfg.clock_division,
                          cfg.break_inputs[0]);

    detail::configure_bdt(slave::regs,
                          slave::clock_frequency<emb::units::hz_f32>(),
                          cfg.deadtime,
                          cfg.clock_division,
                          cfg.break_inputs[1]);

    configure_channels(cfg.leading_leg, half_period_ticks_);
    if (cfg.trigger_phase) configure_adc_trigger(*cfg.trigger_phase);
    master::regs.CEG = TMR_CEG_UEG;
    slave::regs.CEG = TMR_CEG_UEG;

    master_out_.emplace(cfg.legs[0], master::gpio_altfunc);
    slave_out_.emplace(cfg.legs[1], slave::gpio_altfunc);

    // Interrupt configuration
    emb::mmio::read(master::regs.DIEN).set(TMR_DIEN_UIEN).write();
    set_irq_priority(update_irqn_, cfg.update_irq_priority);
    if (master_bkin_) {
      emb::mmio::read(master::regs.DIEN).set(TMR_DIEN_BRKIEN).write();
      set_irq_priority(master_break_irqn_, cfg.break_irq_priority);
    }
    if (slave_bkin_) {
      emb::mmio::read(slave::regs.DIEN).set(TMR_DIEN_BRKIEN).write();
      set_irq_priority(slave_break_irqn_, cfg.break_irq_priority);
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

  // Call before start_timer(). With TIM1 outputs enabled, CH4 supplies a
  // rising edge for the injected ADC trigger TIM1_CC4 once per master period.
  // Phase is measured from counter rollover, independently of the leg overlap.
  void configure_adc_trigger(emb::unsigned_pu_f32 phase)
  {
    assert(!emb::mmio::test(master::regs.CTRL1, TMR_CTRL1_CNTEN));

    auto const period_ticks = 2u * half_period_ticks_;
    auto const tick = static_cast<std::uint32_t>(
        phase.value() * static_cast<float>(period_ticks) + 0.5f);

    emb::mmio::read(master::regs.CCEN)
        .clear(tim::channel4::ccen_output_enable)
        .write();
    emb::mmio::read(master::regs.CCM2)
        .clear(TMR_CCM2_CC4SEL | tim::channel4::ccm_oc_preload_enable)
        .modify({tim::channel4::ccm_oc_mode_mask, tim::oc_mode::pwm2})
        .write();
    // PWM2 needs both a low and a high tick to produce a rising edge.
    master::regs.CC4 = std::clamp<std::uint32_t>(tick, 1u, period_ticks - 1u);
    emb::mmio::read(master::regs.CTRL2)
        .clear(tim::channel4::ctrl2_output_idle_state)
        .write();
    emb::mmio::read(master::regs.CCEN)
        .clear(tim::channel4::ccen_output_polarity)
        .set(tim::channel4::ccen_output_enable)
        .write();
  }

  void start_timer()
  {
    tim::acknowledge_update<master>();
    tim::acknowledge_update<slave>();
    nvic::clear_pending_irq(update_irqn_);
    nvic::enable_irq(update_irqn_);

    // Leave any break latched before startup for the handler.
    if (master_bkin_) nvic::enable_irq(master_break_irqn_);
    if (slave_bkin_) nvic::enable_irq(slave_break_irqn_);

    set_overlap(emb::unsigned_pu_f32{0});

    tim::enable_counter<slave>();
    tim::enable_counter<master>();
  }

  bool any_leg_enabled() const
  {
    return emb::mmio::test(master::regs.BDT, TMR_BDT_MOEN)
        || emb::mmio::test(slave::regs.BDT, TMR_BDT_MOEN);
  }

  bool both_legs_enabled() const
  {
    return emb::mmio::test(master::regs.BDT, TMR_BDT_MOEN)
        && emb::mmio::test(slave::regs.BDT, TMR_BDT_MOEN);
  }

  bool break_input_asserted() const
  {
    bool const master_asserted =
        master_bkin_
            ? std::uint32_t(std::to_underlying(master_bkin_->read_level()))
                  == emb::mmio::read(master::regs.BDT, TMR_BDT_BRKPOL)
            : false;
    bool const slave_asserted =
        slave_bkin_
            ? std::uint32_t(std::to_underlying(slave_bkin_->read_level()))
                  == emb::mmio::read(slave::regs.BDT, TMR_BDT_BRKPOL)
            : false;
    return master_asserted || slave_asserted;
  }

  void enable_break_interrupt()
  {
    if (master_bkin_) tim::enable_break_interrupt<master>();
    if (slave_bkin_) tim::enable_break_interrupt<slave>();
  }

  void disable_break_interrupt()
  {
    tim::disable_break_interrupt<master>();
    tim::disable_break_interrupt<slave>();
  }

  [[nodiscard]] bool try_enable_outputs()
  {
    // Do not let the ISR acknowledge a break between the check and MOEN.
    nvic::irq_guard guard;

    auto const break_latched = [] {
      return tim::break_flag<master>() || tim::break_flag<slave>();
    };

    if (!break_input_asserted() && !break_latched()) {
      emb::mmio::read(master::regs.BDT).set(TMR_BDT_MOEN).write();
      emb::mmio::read(slave::regs.BDT).set(TMR_BDT_MOEN).write();
      // Interrupt masking does not prevent the timer from latching a pulse.
      if (!break_latched()) return true;
    }

    disable_outputs();
    return false;
  }

  void disable_outputs()
  {
    emb::mmio::read(master::regs.BDT).clear(TMR_BDT_MOEN).write();
    emb::mmio::read(slave::regs.BDT).clear(TMR_BDT_MOEN).write();
  }

  void set_overlap(emb::unsigned_pu_f32 overlap)
  {
    master::regs.CC1 = phase_compare(overlap);
    overlap_ = overlap;
  }
private:
  std::uint32_t phase_compare(emb::unsigned_pu_f32 overlap) const
  {
    auto const shift = static_cast<std::uint32_t>(
        overlap.value() * float(half_period_ticks_) + 0.5f);
    return leading_leg_ == psfb2_leading_leg::a ? shift
                                                : half_period_ticks_ - shift;
  }

  static void configure_channels(psfb2_leading_leg leading_leg,
                                 uint32_t half_period_ticks)
  {
    emb::mmio::read(master::regs.*tim::channel1::ccm_reg)
        .set(tim::channel1::ccm_oc_preload_enable)
        .modify({tim::channel1::ccm_oc_mode_mask, tim::oc_mode::frozen})
        .write();

    bool const leading_a = leading_leg == psfb2_leading_leg::a;

    master::regs.*tim::channel1::cc_reg = leading_a ? 0 : half_period_ticks;

    configure_output_channel<master, tim::channel2>(tim::oc_mode::pwm1,
                                                    half_period_ticks);
    configure_output_channel<slave, tim::channel1>(
        leading_a ? tim::oc_mode::pwm1 : tim::oc_mode::pwm2,
        half_period_ticks);

    emb::mmio::read(master::regs.CTRL2)
        .modify({TMR_CTRL2_MMSEL, tim::trigger_output::compare_pulse})
        .write();

    emb::mmio::read(slave::regs.SMCTRL)
        .modify({{TMR_SMCTRL_TRGSEL, 0b000u},  // ITR0 = TIM1_TRGO
                 {TMR_SMCTRL_SMFSEL, 0b100u}}) // Reset mode
        .write();
  }

  template<tim::advanced_timer Tim, tim::timer_channel Ch>
  static void configure_output_channel(tim::oc_mode mode,
                                       uint32_t half_period_ticks)
  {
    emb::mmio::read(Tim::regs.*Ch::ccm_reg)
        .set(Ch::ccm_oc_preload_enable)
        .modify({emb::mmio::unchecked, Ch::ccm_oc_mode_mask, mode})
        .write();

    emb::mmio::read(Tim::regs.CCEN)
        .set(Ch::ccen_output_enable | Ch::ccen_output_n_enable)
        .clear(Ch::ccen_output_polarity | Ch::ccen_output_n_polarity)
        .write();

    emb::mmio::read(Tim::regs.CTRL2)
        .clear(Ch::ctrl2_output_idle_state | Ch::ctrl2_output_n_idle_state)
        .write();

    Tim::regs.*Ch::cc_reg = half_period_ticks;
  }
};

} // namespace apm32::f4::pwm
