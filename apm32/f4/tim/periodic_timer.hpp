#pragma once

#include <apm32/f4/tim.hpp>

#include <emb/mmio.hpp>

#include <cstdint>
#include <limits>
#include <utility>

namespace apm32::f4::tim {

struct periodic_timer_config {
  emb::units::hz_f32 frequency;
  std::optional<std::uint16_t> prescaler;
  nvic::irq_priority irq_priority;
  std::optional<trigger_output> trgo;
};

namespace detail {

void configure_timebase(registers& regs,
                        emb::units::hz_f32 clk_freq,
                        periodic_timer_config const& conf,
                        std::uint32_t counter_max);

} // namespace detail

template<general_purpose_timer Tim>
class periodic_timer {
public:
  using instance = Tim;
private:
  static inline registers& regs = instance::regs;

  static constexpr nvic::irq_number const update_irqn_ = instance::update_irqn;

  emb::units::sec_f32 period_;
public:
  periodic_timer(periodic_timer const&) = delete;
  periodic_timer& operator=(periodic_timer const&) = delete;
  periodic_timer(periodic_timer&&) = delete;
  periodic_timer& operator=(periodic_timer&&) = delete;

  periodic_timer(periodic_timer_config conf)
  {
    period_ = 1.f / conf.frequency;
    if (!conf.prescaler.has_value()) {
      conf.prescaler =
          calculate_prescaler<instance>(conf.frequency, counter_mode::up);
    }

    instance::enable_clock();

    detail::configure_timebase(
        regs,
        instance::template clock_frequency<emb::units::hz_f32>(),
        conf,
        std::numeric_limits<typename instance::counter_type>::max());

    // Trigger output
    if constexpr (master_timer<Tim>) {
      if (conf.trgo) {
        emb::mmio::read(regs.CTRL2)
            .modify({emb::mmio::unchecked, TMR_CTRL2_MMSEL, *conf.trgo})
            .write();
      }
    }

    // Interrupt configuration
    emb::mmio::read(regs.DIEN).set(TMR_DIEN_UIEN).write();
    set_irq_priority(update_irqn_, conf.irq_priority);
  }

  emb::units::sec_f32 period() const
  {
    return period_;
  }

  void enable()
  {
    ack_update_interrupt();
    nvic::clear_pending_irq(update_irqn_);
    nvic::enable_irq(update_irqn_);
    enable_counter();
  }

  void ack_update_interrupt()
  {
    emb::mmio::clear_w0(regs.STS, TMR_STS_UIFLG);
  }
private:
  void enable_counter()
  {
    emb::mmio::read(regs.CTRL1).set(TMR_CTRL1_CNTEN).write();
  }

  void disable_counter()
  {
    emb::mmio::read(regs.CTRL1).clear(TMR_CTRL1_CNTEN).write();
  }
};

} // namespace apm32::f4::tim
