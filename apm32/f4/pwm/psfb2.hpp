#pragma once

#include <apm32/f4/pwm.hpp>

#include <apm32/f4/gpio/alternate_pin.hpp>
#include <apm32/f4/nvic.hpp>
#include <apm32/f4/tim.hpp>
#include <apm32/f4/tim/channels.hpp>

#include <emb/chrono.hpp>
#include <emb/math/clamped.hpp>
#include <emb/mmio.hpp>
#include <emb/units.hpp>

#include <array>
#include <cstdint>
#include <optional>

namespace apm32::f4::pwm {

enum class psfb2_leading_leg : uint32_t {
  a,
  b
};

enum class psfb2_period_source : uint32_t {
  tim1_overflow,
  tim2_trgo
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
  std::optional<emb::unsigned_pu_f32> adc_trigger_phase;
  psfb2_period_source period_source;
  // Maximum TIM2_TRGO interval deviation as a fraction of the nominal period.
  emb::unsigned_pu_f32 period_tolerance;
};

class psfb2 {
public:
  using master = tim::tim1;
  using slave = tim::tim8;
  using counter_type = master::counter_type;
private:
  emb::units::sec_f32 period_;
  emb::units::sec_f32 deadtime_;
  emb::unsigned_pu_f32 overlap_{0};

  psfb2_leading_leg leading_leg_;
  std::uint32_t half_period_ticks_;
  std::uint32_t min_period_ticks_;
  bool external_period_;

  std::optional<detail::leg_outputs> master_out_;
  std::optional<detail::leg_outputs> slave_out_;
  std::optional<gpio::alternate_pin> master_bkin_;
  std::optional<gpio::alternate_pin> slave_bkin_;
public:
  psfb2(psfb2 const&) = delete;
  psfb2& operator=(psfb2 const&) = delete;
  psfb2(psfb2&&) = delete;
  psfb2& operator=(psfb2&&) = delete;

  // With tim2_trgo, the caller must start TIM2 after construction and
  // before calling start_timer().
  psfb2(psfb2_config cfg);

  // Nominal period, independent of the instantaneous TIM2 correction.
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
  // Phase is measured from rollover or TRGI reset in nominal period units.
  void configure_adc_trigger(emb::unsigned_pu_f32 phase);

  // Call once. In external mode the local TIM2 must already supply TRGO.
  void start_timer();

  // Call from TMR1_CC_IRQHandler. Mask the interrupt but keep CC3IFLG
  // latched so that a returning TRGO cannot re-enable the bridge.
  [[nodiscard]] bool handle_period_timeout()
  {
    if (!external_period_
        || !emb::mmio::test(master::regs.DIEN, TMR_DIEN_CC3IEN)
        || !tim::capture_compare_flag<master, tim::channel3>())
      return false;

    disable_outputs();
    emb::mmio::read(master::regs.DIEN).clear(TMR_DIEN_CC3IEN).write();
    return true;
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

  bool break_input_asserted() const;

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

  [[nodiscard]] bool try_enable_outputs();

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
  bool period_ready() const;

  void configure_period_source(std::uint32_t period_ticks,
                               emb::unsigned_pu_f32 tolerance);

  void configure_slave_mode_selection();

  std::uint32_t phase_compare(emb::unsigned_pu_f32 overlap) const
  {
    auto const shift = static_cast<std::uint32_t>(
        overlap.value() * float(half_period_ticks_) + 0.5f);
    return leading_leg_ == psfb2_leading_leg::a ? shift
                                                : half_period_ticks_ - shift;
  }

  static void configure_channels(psfb2_leading_leg leading_leg,
                                 std::uint32_t half_period_ticks);
};

} // namespace apm32::f4::pwm
