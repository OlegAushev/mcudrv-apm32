#pragma once

#include <apm32/device.hpp>

#include <apm32/f4/core.hpp>
#include <apm32/f4/gpio.hpp>
#include <apm32/f4/nvic.hpp>
#include <apm32/f4/rcc.hpp>

#include <emb/meta.hpp>
#include <emb/mmio.hpp>
#include <emb/panic.hpp>
#include <emb/units.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace apm32::f4::tim {

using registers = TMR_TypeDef;

inline constexpr std::size_t timer_count = 14;

struct tim1 {
  static inline registers& regs = *TMR1;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 4;

  static constexpr nvic::irq_number update_irqn = TMR1_UP_TMR10_IRQn;
  static constexpr nvic::irq_number break_irqn = TMR1_BRK_TMR9_IRQn;
  static constexpr nvic::irq_number capture_compare_irqn = TMR1_CC_IRQn;

  template<typename T>
  static constexpr auto clock_frequency = rcc::pclk2_timer_frequency<T>;

  static constexpr auto enable_clock = []() {
    emb::mmio::read(RCM->APB2CLKEN).set(RCM_APB2CLKEN_TMR1EN).write();
  };

  static constexpr std::uint32_t gpio_altfunc = gpio::altfunc::tmr1;
};

struct tim2 {
  static inline registers& regs = *TMR2;

  using counter_type = std::uint32_t;
  static constexpr unsigned io_channel_count = 4;

  static constexpr nvic::irq_number update_irqn = TMR2_IRQn;
  static constexpr nvic::irq_number capture_compare_irqn = TMR2_IRQn;

  template<typename T>
  static constexpr auto clock_frequency = rcc::pclk1_timer_frequency<T>;

  static constexpr auto enable_clock = []() {
    emb::mmio::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_TMR2EN).write();
  };

  static constexpr std::uint32_t gpio_altfunc = gpio::altfunc::tmr2;
};

struct tim3 {
  static inline registers& regs = *TMR3;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 4;

  static constexpr nvic::irq_number update_irqn = TMR3_IRQn;
  static constexpr nvic::irq_number capture_compare_irqn = TMR3_IRQn;

  template<typename T>
  static constexpr auto clock_frequency = rcc::pclk1_timer_frequency<T>;

  static constexpr auto enable_clock = []() {
    emb::mmio::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_TMR3EN).write();
  };

  static constexpr std::uint32_t gpio_altfunc = gpio::altfunc::tmr3;
};

struct tim4 {
  static inline registers& regs = *TMR4;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 4;

  static constexpr nvic::irq_number update_irqn = TMR4_IRQn;
  static constexpr nvic::irq_number capture_compare_irqn = TMR4_IRQn;

  template<typename T>
  static constexpr auto clock_frequency = rcc::pclk1_timer_frequency<T>;

  static constexpr auto enable_clock = []() {
    emb::mmio::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_TMR4EN).write();
  };

  static constexpr std::uint32_t gpio_altfunc = gpio::altfunc::tmr4;
};

struct tim5 {
  static inline registers& regs = *TMR5;

  using counter_type = std::uint32_t;
  static constexpr unsigned io_channel_count = 4;

  static constexpr nvic::irq_number update_irqn = TMR5_IRQn;
  static constexpr nvic::irq_number capture_compare_irqn = TMR5_IRQn;

  template<typename T>
  static constexpr auto clock_frequency = rcc::pclk1_timer_frequency<T>;

  static constexpr auto enable_clock = []() {
    emb::mmio::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_TMR5EN).write();
  };

  static constexpr std::uint32_t gpio_altfunc = gpio::altfunc::tmr5;
};

struct tim6 {
  static inline registers& regs = *TMR6;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 0;

  static void enable_clock()
  {
    emb::mmio::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_TMR6EN).write();
  }
};

struct tim7 {
  static inline registers& regs = *TMR7;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 0;

  static void enable_clock()
  {
    emb::mmio::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_TMR7EN).write();
  }
};

struct tim8 {
  static inline registers& regs = *TMR8;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 4;

  static constexpr nvic::irq_number update_irqn = TMR8_UP_TMR13_IRQn;
  static constexpr nvic::irq_number break_irqn = TMR8_BRK_TMR12_IRQn;
  static constexpr nvic::irq_number capture_compare_irqn = TMR8_CC_IRQn;

  template<typename T>
  static constexpr auto clock_frequency = rcc::pclk2_timer_frequency<T>;

  static constexpr auto enable_clock = []() {
    emb::mmio::read(RCM->APB2CLKEN).set(RCM_APB2CLKEN_TMR8EN).write();
  };

  static constexpr std::uint32_t gpio_altfunc = gpio::altfunc::tmr8;
};

struct tim9 {
  static inline registers& regs = *TMR9;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 2;

  static void enable_clock()
  {
    emb::mmio::read(RCM->APB2CLKEN).set(RCM_APB2CLKEN_TMR9EN).write();
  }
};

struct tim10 {
  static inline registers& regs = *TMR10;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 1;

  static void enable_clock()
  {
    emb::mmio::read(RCM->APB2CLKEN).set(RCM_APB2CLKEN_TMR10EN).write();
  }
};

struct tim11 {
  static inline registers& regs = *TMR11;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 1;

  static void enable_clock()
  {
    emb::mmio::read(RCM->APB2CLKEN).set(RCM_APB2CLKEN_TMR11EN).write();
  }
};

struct tim12 {
  static inline registers& regs = *TMR12;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 2;

  static void enable_clock()
  {
    emb::mmio::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_TMR12EN).write();
  }
};

struct tim13 {
  static inline registers& regs = *TMR13;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 1;

  static void enable_clock()
  {
    emb::mmio::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_TMR13EN).write();
  }
};

struct tim14 {
  static inline registers& regs = *TMR14;

  using counter_type = std::uint16_t;
  static constexpr unsigned io_channel_count = 1;

  static void enable_clock()
  {
    emb::mmio::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_TMR14EN).write();
  }
};

template<typename T>
concept timer_instance = emb::same_as_any<T,
                                          tim1,
                                          tim2,
                                          tim3,
                                          tim4,
                                          tim5,
                                          tim6,
                                          tim7,
                                          tim8,
                                          tim9,
                                          tim10,
                                          tim11,
                                          tim12,
                                          tim13,
                                          tim14>;

template<typename T>
concept advanced_timer = emb::same_as_any<T, tim1, tim8>;

template<typename T>
concept general_purpose_timer = emb::same_as_any<T,
                                                 tim2,
                                                 tim3,
                                                 tim4,
                                                 tim5,
                                                 tim9,
                                                 tim10,
                                                 tim11,
                                                 tim12,
                                                 tim13,
                                                 tim14>;

template<typename T>
concept timer_32bit =
    timer_instance<T> && std::same_as<typename T::counter_type, std::uint32_t>;

template<typename T>
concept basic_timer = emb::same_as_any<T, tim6, tim7>;

template<typename T>
concept master_timer =
    emb::same_as_any<T, tim1, tim2, tim3, tim4, tim5, tim6, tim7, tim8>;

enum class clock_division : std::uint32_t {
  div1 = 0b00u,
  div2 = 0b01u,
  div4 = 0b10u
};

enum class count_direction : std::uint32_t {
  up,
  down
};

enum class counter_mode : std::uint32_t {
  up,
  down,
  updown
};

enum class trigger_output : std::uint32_t {
  reset,
  enable,
  update,
  compare_pulse,
  oc1ref,
  oc2ref,
  oc3ref,
  oc4ref
};

// clang-format off
enum class oc_mode : std::uint32_t {
  frozen         = 0b000u,
  toggle         = 0b011u,
  force_inactive = 0b100u,
  pwm1           = 0b110u,
  pwm2           = 0b111u
};
// clang-format on

// clang-format off
enum class slave_mode : std::uint32_t {
  disabled         = 0b000u,
  encoder_1        = 0b001u,
  encoder_2        = 0b010u,
  encoder_3        = 0b011u,
  reset            = 0b100u,
  gated            = 0b101u,
  trigger          = 0b110u,
  external_clock_1 = 0b111u,
};
// clang-format on

template<timer_instance Tim>
void enable_counter()
{
  emb::mmio::read(Tim::regs.CTRL1).set(TMR_CTRL1_CNTEN).write();
}

template<timer_instance Tim>
void disable_counter()
{
  emb::mmio::read(Tim::regs.CTRL1).clear(TMR_CTRL1_CNTEN).write();
}

template<timer_instance Tim>
bool update_flag()
{
  return emb::mmio::test(Tim::regs.STS, TMR_STS_UIFLG);
}

template<timer_instance Tim>
void acknowledge_update()
{
  emb::mmio::clear_w0(Tim::regs.STS, TMR_STS_UIFLG);
}

template<advanced_timer Tim>
void enable_break_interrupt()
{
  emb::mmio::read(Tim::regs.DIEN).set(TMR_DIEN_BRKIEN).write();
}

template<advanced_timer Tim>
void disable_break_interrupt()
{
  emb::mmio::read(Tim::regs.DIEN).clear(TMR_DIEN_BRKIEN).write();
}

template<timer_instance Tim>
bool break_flag()
{
  return emb::mmio::test(Tim::regs.STS, TMR_STS_BRKIFLG);
}

template<timer_instance Tim>
void acknowledge_break()
{
  emb::mmio::clear_w0(Tim::regs.STS, TMR_STS_BRKIFLG);
}

namespace detail {

template<timer_instance Tim>
constexpr std::uint16_t calculate_prescaler(emb::units::hz_f32 clk_freq,
                                            emb::units::hz_f32 tim_freq,
                                            counter_mode mode)
{
  std::uint32_t clk_freq_u32 = static_cast<std::uint32_t>(clk_freq.value);
  std::uint32_t tim_freq_u32 = static_cast<std::uint32_t>(tim_freq.value);

  // constexpr replacement for std::div (must be constrexpr since c++23, but...)
  std::uint32_t total_ticks =
      clk_freq_u32 / tim_freq_u32 + (clk_freq_u32 % tim_freq_u32 != 0) - 1;
  if (mode == counter_mode::updown) {
    total_ticks = (total_ticks + 1) / 2;
  }

  std::uint32_t ret =
      total_ticks / std::numeric_limits<typename Tim::counter_type>::max();
  if (ret > UINT16_MAX) emb::panic();

  return static_cast<std::uint16_t>(ret);
}

} // namespace detail

template<timer_instance Tim>
std::uint16_t calculate_prescaler(emb::units::hz_f32 tim_freq,
                                  counter_mode mode)
{
  return detail::calculate_prescaler<Tim>(
      Tim::template clock_frequency<emb::units::hz_f32>(),
      tim_freq,
      mode);
}

} // namespace apm32::f4::tim
