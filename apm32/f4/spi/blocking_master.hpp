#pragma once

#include <apm32/f4/spi.hpp>

#include <apm32/f4/chrono.hpp>
#include <apm32/f4/gpio/alternate_pin.hpp>
#include <apm32/f4/gpio/output_pin.hpp>

#include <emb/chrono.hpp>
#include <emb/expected.hpp>
#include <emb/mmio.hpp>
#include <emb/panic.hpp>
#include <emb/spi/device.hpp>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>

namespace apm32::f4::spi {

template<std::size_t SlaveCount>
struct blocking_master_config {
  mosi_pin_config mosi_pin;
  miso_pin_config miso_pin;
  clk_pin_config clk_pin;
  std::array<ss_pin_config, SlaveCount> ss_pins;
  emb::units::hz_f32 clk_frequency;
  clock_polarity cpol;
  clock_phase cpha;
  spi::bit_order bit_order;
  std::chrono::milliseconds timeout;
};

template<spi_instance Instance,
         frame_format FrameFormat,
         std::size_t SlaveCount>
class blocking_master {
public:
  using instance = Instance;
  using frame_type = FrameFormat;
  using error_type = error;

  // What `read` clocks out while the selected part drives MISO. The part
  // ignores MOSI during a read, so the value only has to be something.
  static constexpr frame_type idle_frame{};
private:
  using timeout_t = emb::chrono::timeout<chrono::steady_clock>;

  static inline registers& regs = instance::regs;

  std::optional<gpio::alternate_pin> mosi_pin_;
  std::optional<gpio::alternate_pin> miso_pin_;
  std::optional<gpio::alternate_pin> clk_pin_;
  std::array<std::optional<gpio::output_pin>, SlaveCount> ss_pins_;
  std::chrono::milliseconds timeout_{};
public:
  blocking_master(blocking_master const&) = delete;
  blocking_master& operator=(blocking_master const&) = delete;
  blocking_master(blocking_master&&) = delete;
  blocking_master& operator=(blocking_master&&) = delete;

  blocking_master(blocking_master_config<SlaveCount> const& config)
      : timeout_(config.timeout)
  {
    instance::enable_clock();

    auto const prescaler = calculate_prescaler<instance>(config.clk_frequency);
    auto const cpha = std::to_underlying(config.cpha) & 1u;
    auto const cpol = std::to_underlying(config.cpol) & 1u;
    auto const lsb_first = std::to_underlying(config.bit_order) & 1u;
    emb::mmio::read(regs.CTRL1)
        .modify({emb::mmio::unchecked, SPI_CTRL1_CPHA, cpha})
        .modify({emb::mmio::unchecked, SPI_CTRL1_CPOL, cpol})
        .modify({emb::mmio::unchecked, SPI_CTRL1_BRSEL, prescaler})
        .modify({emb::mmio::unchecked, SPI_CTRL1_LSBSEL, lsb_first})
        .set(SPI_CTRL1_MSMCFG | SPI_CTRL1_SSEN | SPI_CTRL1_ISSEL)
        .clear(SPI_CTRL1_RXOMEN | SPI_CTRL1_BMEN)
        .modify({SPI_CTRL1_DFLSEL, std::is_same_v<FrameFormat, std::uint16_t>})
        .write();

    mosi_pin_.emplace(
        gpio::alternate_pin_config{.port = config.mosi_pin.port,
                                   .pin = config.mosi_pin.pin,
                                   .pull = gpio::pull::none,
                                   .output_type = gpio::output_type::pushpull,
                                   .speed = pin_speed(config.clk_frequency),
                                   .altfunc = instance::gpio_altfunc});

    miso_pin_.emplace(
        gpio::alternate_pin_config{.port = config.miso_pin.port,
                                   .pin = config.miso_pin.pin,
                                   .pull = gpio::pull::none,
                                   .output_type = gpio::output_type::pushpull,
                                   .speed = pin_speed(config.clk_frequency),
                                   .altfunc = instance::gpio_altfunc});

    clk_pin_.emplace(
        gpio::alternate_pin_config{.port = config.clk_pin.port,
                                   .pin = config.clk_pin.pin,
                                   .pull = gpio::pull::none,
                                   .output_type = gpio::output_type::pushpull,
                                   .speed = pin_speed(config.clk_frequency),
                                   .altfunc = instance::gpio_altfunc});

    for (auto i = 0uz; i < ss_pins_.size(); ++i) {
      ss_pins_[i].emplace(
          gpio::output_pin_config{.port = config.ss_pins[i].port,
                                  .pin = config.ss_pins[i].pin,
                                  .pull = gpio::pull::none,
                                  .output_type = gpio::output_type::pushpull,
                                  .speed = pin_speed(config.clk_frequency),
                                  .polarity = emb::gpio::polarity::active_low});
      ss_pins_[i]->reset();
    }

    enable<instance>();
  }

  void select()
    requires(SlaveCount == 1)
  {
    ss_pins_[0]->set();
  }

  template<std::size_t Idx>
  void select()
  {
    std::get<Idx>(ss_pins_)->set();
  }

  void select(std::size_t idx)
  {
    ss_pins_[idx]->set();
  }

  void release()
    requires(SlaveCount == 1)
  {
    ss_pins_[0]->reset();
  }

  template<std::size_t Idx>
  void release()
  {
    std::get<Idx>(ss_pins_)->reset();
  }

  void release(std::size_t idx)
  {
    ss_pins_[idx]->reset();
  }

  void assert_cs(emb::spi::cs_timing timing)
    requires(SlaveCount == 1)
  {
    auto _ = wait_idle();
    auto _ = try_get();
    select();
    if (timing.setup > std::chrono::nanoseconds::zero()) {
      chrono::high_resolution_clock::delay(timing.setup);
    }
  }

  void deassert_cs(emb::spi::cs_timing timing)
    requires(SlaveCount == 1)
  {
    auto _ = wait_idle();
    if (timing.hold > std::chrono::nanoseconds::zero()) {
      chrono::high_resolution_clock::delay(timing.hold);
    }
    release();
  }

  bool busy() const
  {
    return emb::mmio::test(regs.STS, SPI_STS_BSYFLG);
  }

  bool rx_empty() const
  {
    return !emb::mmio::test(regs.STS, SPI_STS_RXBNEFLG);
  }

  bool tx_empty() const
  {
    return emb::mmio::test(regs.STS, SPI_STS_TXBEFLG);
  }

  bool can_get() const
  {
    return !rx_empty();
  }

  bool can_put() const
  {
    return tx_empty();
  }

  std::optional<FrameFormat> try_get() const
  {
    if (can_get()) {
      return static_cast<FrameFormat>(regs.DATA);
    }
    return {};
  }

  std::optional<FrameFormat> try_put(FrameFormat data)
  {
    if (can_put()) {
      regs.DATA = data;
      return data;
    }
    return {};
  }

  std::expected<FrameFormat, error> get(std::chrono::milliseconds timeout) const
  {
    if (emb::mmio::test(regs.STS, SPI_STS_OVRFLG)) {
      clear_overrun();
      return std::unexpected(error::overrun);
    }
    timeout_t t(timeout);
    while (rx_empty()) {
      if (t.expired()) return std::unexpected(error::timeout);
    }
    return static_cast<FrameFormat>(regs.DATA);
  }

  std::expected<void, error> put(FrameFormat data,
                                 std::chrono::milliseconds timeout)
  {
    if (emb::mmio::test(regs.STS, SPI_STS_OVRFLG)) {
      clear_overrun();
      return std::unexpected(error::overrun);
    }
    timeout_t t(timeout);
    while (!tx_empty()) {
      if (t.expired()) return std::unexpected(error::timeout);
    }
    regs.DATA = data;
    return {};
  }

  std::expected<FrameFormat, error> transfer(FrameFormat tx_data,
                                             std::chrono::milliseconds timeout)
  {
    return put(tx_data, timeout).and_then([&]() { return get(timeout); });
  }

  std::expected<void, error> wait_idle(std::chrono::milliseconds timeout)
  {
    timeout_t t(timeout);
    while (!tx_empty() || busy()) {
      if (t.expired()) return std::unexpected(error::timeout);
    }
    return {};
  }

  std::chrono::milliseconds timeout() const
  {
    return timeout_;
  }

  std::expected<void, error> wait_idle()
  {
    return wait_idle(timeout_);
  }

  std::expected<void, error> write(std::span<FrameFormat const> src)
  {
    for (auto frame : src) {
      EMB_TRY(transfer(frame, timeout_));
    }
    return {};
  }

  std::expected<void, error> read(std::span<FrameFormat> dest)
  {
    for (auto& frame : dest) {
      frame = EMB_TRY(transfer(idle_frame, timeout_));
    }
    return {};
  }

  std::expected<void, error> transfer(std::span<FrameFormat const> src,
                                      std::span<FrameFormat> dest)
  {
    if (src.size() != dest.size()) emb::panic();
    for (auto i = 0uz; i < src.size(); ++i) {
      dest[i] = EMB_TRY(transfer(src[i], timeout_));
    }
    return {};
  }

private:
  void clear_overrun() const
  {
    [[maybe_unused]] auto volatile d = regs.DATA;
    [[maybe_unused]] auto volatile s = regs.STS;
  }
};

} // namespace apm32::f4::spi
