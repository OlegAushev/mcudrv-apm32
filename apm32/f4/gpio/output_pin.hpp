#pragma once

#include <apm32/device.hpp>

#include <apm32/f4/gpio.hpp>
#include <apm32/f4/gpio/pin_base.hpp>

#include <emb/gpio.hpp>
#include <emb/signal/digital.hpp>

#include <cstdint>

namespace apm32::f4::gpio {

class output_pin : public detail::pin_base {
private:
  emb::signal::polarity const polarity_;
public:
  explicit output_pin(
      output_pin_config const& conf,
      emb::signal::state init_state = emb::signal::state::inactive)
      : detail::pin_base(conf), polarity_(conf.polarity)
  {
    set(init_state);
  }

  output_pin(output_pin const& other) = delete;
  output_pin& operator=(output_pin const& other) = delete;
  output_pin(output_pin&& other) = delete;
  output_pin& operator=(output_pin&& other) = delete;

  emb::signal::polarity polarity() const
  {
    return polarity_;
  }

  emb::signal::level read_level() const
  {
    if ((regs_->IDATA & pin_) != 0) {
      return emb::signal::level::high;
    }
    return emb::signal::level::low;
  }

  void set_level(emb::signal::level lvl)
  {
    if (lvl == emb::signal::level::high) {
      regs_->BSC = std::uint32_t(pin_);
    }
    else {
      regs_->BSC = std::uint32_t(pin_) << 16;
    }
  }

  emb::signal::state read() const
  {
    return emb::signal::to_state(read_level(), polarity_);
  }

  void set(emb::signal::state s = emb::signal::state::active)
  {
    set_level(emb::signal::to_level(s, polarity_));
  }

  void reset()
  {
    set(emb::signal::state::inactive);
  }

  void toggle()
  {
    std::uint16_t const out = static_cast<std::uint16_t>(regs_->ODATA);
    regs_->BSC = std::uint32_t(~out & pin_) | (std::uint32_t(out & pin_) << 16);
  }
};

static_assert(emb::gpio::output<output_pin>);

} // namespace apm32::f4::gpio
