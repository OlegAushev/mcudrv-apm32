#include <apm32/f4/pwm/psfb2.hpp>

#include <emb/mmio.hpp>
#include <emb/panic.hpp>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <utility>

namespace apm32::f4::pwm {

namespace {

constexpr auto max_arr = std::numeric_limits<psfb2::counter_type>::max();

template<tim::advanced_timer Tim, tim::timer_channel Ch>
void configure_output_channel(tim::oc_mode mode,
                              std::uint32_t half_period_ticks)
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

} // namespace

psfb2::psfb2(psfb2_config cfg)
{
  leading_leg_ = cfg.leading_leg;
  external_period_ = cfg.period_source == psfb2_period_source::tim2_trgo;
  deadtime_ = emb::units::sec_f32{float(cfg.deadtime.count()) / 1e9f};

  // use prescaler from config or calculate it from required pwm frequency
  if (!cfg.prescaler.has_value()) {
    cfg.prescaler =
        tim::calculate_prescaler<master>(cfg.frequency, tim::counter_mode::up);
  }

  auto const counter_freq = master::clock_frequency<emb::units::hz_f32>()
                          / static_cast<float>(cfg.prescaler.value() + 1);

  master::enable_clock();
  slave::enable_clock();

  float const half_period = 0.5f * (counter_freq / cfg.frequency);
  constexpr auto max_half_period = (max_arr + 1u) / 2u;
  if (!(half_period >= 0.5f && half_period < max_half_period + 0.5f))
    emb::panic();
  half_period_ticks_ = static_cast<std::uint32_t>(half_period + 0.5f);
  auto const period_ticks = 2u * half_period_ticks_;
  period_ = period_ticks / counter_freq;

  emb::mmio::read(master::regs.CTRL1)
      .clear(TMR_CTRL1_CNTEN | TMR_CTRL1_UD | TMR_CTRL1_SPMEN)
      .clear(TMR_CTRL1_URSSEL) // Report TRGI resets through the update IRQ.
      .clear(TMR_CTRL1_CNTDIR | TMR_CTRL1_CAMSEL) // edge-aligned, up counting
      .modify({emb::mmio::unchecked, TMR_CTRL1_CLKDIV, cfg.clock_division})
      .write();

  emb::mmio::read(slave::regs.CTRL1)
      .clear(TMR_CTRL1_CNTEN | TMR_CTRL1_UD | TMR_CTRL1_SPMEN)
      .clear(TMR_CTRL1_CNTDIR | TMR_CTRL1_CAMSEL) // edge-aligned, up counting
      .modify({emb::mmio::unchecked, TMR_CTRL1_CLKDIV, cfg.clock_division})
      .write();

  configure_period_source(period_ticks, cfg.period_tolerance);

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
  if (cfg.adc_trigger_phase) configure_adc_trigger(*cfg.adc_trigger_phase);
  master::regs.CEG = TMR_CEG_UEG;
  slave::regs.CEG = TMR_CEG_UEG;
  configure_slave_mode_selection();

  master_out_.emplace(cfg.legs[0], master::gpio_altfunc);
  slave_out_.emplace(cfg.legs[1], slave::gpio_altfunc);

  // Interrupt configuration
  emb::mmio::read(master::regs.DIEN)
      .clear(TMR_DIEN_CC3IEN)
      .set(TMR_DIEN_UIEN)
      .write();
  set_irq_priority(master::update_irqn, cfg.update_irq_priority);
  if (external_period_)
    set_irq_priority(master::capture_compare_irqn, cfg.break_irq_priority);
  if (master_bkin_) {
    emb::mmio::read(master::regs.DIEN).set(TMR_DIEN_BRKIEN).write();
    set_irq_priority(master::break_irqn, cfg.break_irq_priority);
  }
  if (slave_bkin_) {
    emb::mmio::read(slave::regs.DIEN).set(TMR_DIEN_BRKIEN).write();
    set_irq_priority(slave::break_irqn, cfg.break_irq_priority);
  }
}

void psfb2::configure_period_source(std::uint32_t period_ticks,
                                    emb::unsigned_pu_f32 tolerance)
{
  // Select TRGI with slave mode disabled, before enabling reset mode.
  for (auto* regs : {&master::regs, &slave::regs}) {
    emb::mmio::read(regs->SMCTRL)
        .clear(TMR_SMCTRL_ECEN | TMR_SMCTRL_MSMEN)
        .modify({TMR_SMCTRL_SMFSEL, tim::slave_mode::disabled})
        .write();
  }
  slave::regs.AUTORLD = max_arr;
  emb::mmio::read(slave::regs.SMCTRL)
      .modify({TMR_SMCTRL_TRGSEL, 0b000u}) // ITR0 = TIM1_TRGO
      .write();

  if (!external_period_) {
    min_period_ticks_ = period_ticks;
    master::regs.AUTORLD = period_ticks - 1u;
    return;
  }

  // Round outwards so quantization never narrows the allowed interval.
  auto const rounded =
      std::ceil(tolerance.value() * static_cast<float>(period_ticks));
  if (!(rounded < static_cast<float>(half_period_ticks_))) emb::panic();
  auto const tolerance_ticks = static_cast<std::uint32_t>(rounded);
  auto const deadline = period_ticks + tolerance_ticks + 1u;
  if (deadline > max_arr) emb::panic();
  min_period_ticks_ = period_ticks - tolerance_ticks;
  master::regs.AUTORLD = max_arr;
  emb::mmio::read(master::regs.SMCTRL)
      .modify({TMR_SMCTRL_TRGSEL, 0b001u}) // ITR1 = TIM2_TRGO
      .write();

  // Internal compare only. A timely TRGI resets CNT before it reaches CC3.
  emb::mmio::read(master::regs.CCEN)
      .clear(TMR_CCEN_CC3EN | TMR_CCEN_CC3NEN)
      .write();
  emb::mmio::read(master::regs.CCM2)
      .clear(TMR_CCM2_CC3SEL | tim::channel3::ccm_oc_preload_enable)
      .modify({tim::channel3::ccm_oc_mode_mask, tim::oc_mode::frozen})
      .write();
  master::regs.CC3 = deadline;
}

void psfb2::configure_slave_mode_selection()
{
  emb::mmio::read(slave::regs.SMCTRL)
      .modify({TMR_SMCTRL_SMFSEL, tim::slave_mode::reset})
      .write();
  if (external_period_) {
    emb::mmio::read(master::regs.SMCTRL)
        .modify({TMR_SMCTRL_SMFSEL, tim::slave_mode::reset})
        .write();
  }
}

void psfb2::configure_channels(psfb2_leading_leg leading_leg,
                               std::uint32_t half_period_ticks)
{
  emb::mmio::read(master::regs.*tim::channel1::ccm_reg)
      .set(tim::channel1::ccm_oc_preload_enable)
      .modify({tim::channel1::ccm_oc_mode_mask, tim::oc_mode::frozen})
      .write();

  bool const leading_a = leading_leg == psfb2_leading_leg::a;

  master::regs.*tim::channel1::cc_reg = leading_a ? 0 : half_period_ticks;

  configure_output_channel<master, tim::channel2>(tim::oc_mode::pwm1,
                                                  half_period_ticks);
  configure_output_channel<slave, tim::channel1>(leading_a ? tim::oc_mode::pwm1
                                                           : tim::oc_mode::pwm2,
                                                 half_period_ticks);

  emb::mmio::read(master::regs.CTRL2)
      .modify({TMR_CTRL2_MMSEL, tim::trigger_output::compare_pulse})
      .write();
}

void psfb2::configure_adc_trigger(emb::unsigned_pu_f32 phase)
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
  // PWM2 needs a low and a high tick even in the shortest allowed period.
  master::regs.CC4 =
      std::clamp<std::uint32_t>(tick, 1u, min_period_ticks_ - 1u);
  emb::mmio::read(master::regs.CTRL2)
      .clear(tim::channel4::ctrl2_output_idle_state)
      .write();
  emb::mmio::read(master::regs.CCEN)
      .clear(tim::channel4::ccen_output_polarity)
      .set(tim::channel4::ccen_output_enable)
      .write();
}

void psfb2::start_timer()
{
  if (emb::mmio::test(master::regs.CTRL1, TMR_CTRL1_CNTEN)) return;

  tim::acknowledge_update<master>();
  tim::acknowledge_update<slave>();
  nvic::clear_pending_irq(master::update_irqn);
  nvic::enable_irq(master::update_irqn);

  // Leave any break latched before startup for the handler.
  if (master_bkin_) nvic::enable_irq(master::break_irqn);
  if (slave_bkin_) nvic::enable_irq(slave::break_irqn);

  set_overlap(emb::unsigned_pu_f32{0});

  tim::enable_counter<slave>();
  if (external_period_) {
    tim::acknowledge_capture_compare<master, tim::channel3>();
    nvic::clear_pending_irq(master::capture_compare_irqn);
    nvic::enable_irq(master::capture_compare_irqn);
    emb::mmio::read(master::regs.DIEN).set(TMR_DIEN_CC3IEN).write();
  }
  tim::enable_counter<master>();
  if (external_period_) {
    // Require fresh trigger events on both running timers before MOEN.
    emb::mmio::clear_w0(master::regs.STS, TMR_STS_TRGIFLG);
    emb::mmio::clear_w0(slave::regs.STS, TMR_STS_TRGIFLG);
  }
}

bool psfb2::break_input_asserted() const
{
  bool const master_asserted =
      master_bkin_
          ? std::uint32_t(std::to_underlying(master_bkin_->read_level()))
                == emb::mmio::read(master::regs.BDT, TMR_BDT_BRKPOL)
          : false;
  bool const slave_asserted =
      slave_bkin_ ? std::uint32_t(std::to_underlying(slave_bkin_->read_level()))
                        == emb::mmio::read(slave::regs.BDT, TMR_BDT_BRKPOL)
                  : false;
  return master_asserted || slave_asserted;
}

bool psfb2::period_ready() const
{
  if (!external_period_) return true;
  return emb::mmio::test(master::regs.DIEN, TMR_DIEN_CC3IEN)
      && emb::mmio::test(master::regs.STS, TMR_STS_TRGIFLG)
      && emb::mmio::test(slave::regs.STS, TMR_STS_TRGIFLG)
      && !tim::capture_compare_flag<master, tim::channel3>();
}

bool psfb2::try_enable_outputs()
{
  // Do not let the ISR acknowledge a break between the check and MOEN.
  nvic::irq_guard guard;

  auto const break_latched = [] {
    return tim::break_flag<master>() || tim::break_flag<slave>();
  };

  if (period_ready() && !break_input_asserted() && !break_latched()) {
    emb::mmio::read(master::regs.BDT).set(TMR_BDT_MOEN).write();
    emb::mmio::read(slave::regs.BDT).set(TMR_BDT_MOEN).write();
    // Interrupt masking does not prevent the timer from latching a pulse.
    if (!break_latched() && period_ready()) return true;
  }

  disable_outputs();
  return false;
}

} // namespace apm32::f4::pwm
