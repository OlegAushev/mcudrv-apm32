#pragma once

#include <apm32/device.hpp>

#include <apm32/f4/gpio.hpp>
#include <apm32/f4/gpio/pin_base.hpp>

#include <emb/gpio.hpp>
#include <emb/signal/digital.hpp>

namespace apm32::f4::gpio {

class input_pin : public detail::pin_base {
private:
  emb::signal::polarity const polarity_;
public:
  explicit input_pin(input_pin_config const& conf)
      : detail::pin_base(conf), polarity_(conf.polarity)
  {
  }

  input_pin(input_pin const& other) = delete;
  input_pin& operator=(input_pin const& other) = delete;
  input_pin(input_pin&& other) = delete;
  input_pin& operator=(input_pin&& other) = delete;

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

  emb::signal::state read() const
  {
    return emb::signal::to_state(read_level(), polarity_);
  }
};

static_assert(emb::gpio::input<input_pin>);

} // namespace apm32::f4::gpio
