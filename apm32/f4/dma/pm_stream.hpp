#pragma once

#include <apm32/f4/dma.hpp>
#include <apm32/f4/dma/buffer.hpp>

#include <emb/mmio.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace apm32::f4::dma {

struct peripheral_to_memory_stream_config {
  nvic::irq_priority irq_priority;
};

namespace detail {
// DMA PSIZE/MSIZE field encoding: 0b00 byte, 0b01 half-word, 0b10 word.
template<dma_data_type T>
consteval std::uint32_t dma_size_cfg()
{
  if constexpr (sizeof(T) == 1) {
    return 0b00u;
  }
  else if constexpr (sizeof(T) == 2) {
    return 0b01u;
  }
  else {
    return 0b10u;
  }
}

template<dma_stream_instance Stream>
consteval std::uint32_t interrupt_clear_mask()
{
  constexpr std::array<std::uint32_t, 4> offsets = {0, 6, 16, 22};
  return 0b101100u << offsets[Stream::idx % 4]; // TCIF, TEIF, DMEIF
}
} // namespace detail

template<dma_stream_instance Stream,
         dma_request_channel Channel,
         typename Storage>
class peripheral_to_memory_stream {
public:
  using controller_instance = Stream::controller;
  using stream_instance = Stream;
  using request_channel = Channel;
  using storage_type = Storage;
  using memory_buffer_type = typename Storage::buffer_type;
private:
  static inline controller_registers& dma_regs = controller_instance::regs;
  static inline stream_registers& stream_regs = stream_instance::regs;
  static constexpr nvic::irq_number const irqn_ = stream_instance::irqn;

  Storage storage_;
public:
  peripheral_to_memory_stream(peripheral_to_memory_stream const&) = delete;
  peripheral_to_memory_stream&
  operator=(peripheral_to_memory_stream const&) = delete;
  peripheral_to_memory_stream(peripheral_to_memory_stream&&) = delete;
  peripheral_to_memory_stream&
  operator=(peripheral_to_memory_stream&&) = delete;

  peripheral_to_memory_stream(peripheral_to_memory_stream_config const& conf,
                              std::uint32_t volatile* periph_addr)
  {
    controller_instance::enable_clock();

    constexpr auto size_cfg =
        detail::dma_size_cfg<typename memory_buffer_type::element_type>();
    emb::mmio::read(stream_regs.SCFG)
        .modify({{DMA_SCFGx_CHSEL, request_channel::idx},
                 {DMA_SCFGx_DIRCFG, 0b00u}, // periph to memory
                 {DMA_SCFGx_CIRCMEN, 1u},   // circular mode
                 {DMA_SCFGx_PERIM, 0u},     // no periph increment
                 {DMA_SCFGx_MEMIM, 1u},     // memory increment
                 {DMA_SCFGx_PERSIZECFG, size_cfg},
                 {DMA_SCFGx_MEMSIZECFG, size_cfg},
                 {DMA_SCFGx_PRILCFG, 0b10u}}) // high priority
        .write();

    if constexpr (!memory_buffer_type::double_buffer_mode) {
      emb::mmio::read(stream_regs.SCFG).clear(DMA_SCFGx_DBM).write();
      stream_regs.NDATA = memory_buffer_type::size;
      stream_regs.M0ADDR =
          reinterpret_cast<std::uint32_t>(storage_.get().data.data());
    }
    else {
      emb::mmio::read(stream_regs.SCFG).set(DMA_SCFGx_DBM).write();
      stream_regs.NDATA = memory_buffer_type::size;
      stream_regs.M0ADDR =
          reinterpret_cast<std::uint32_t>(storage_.get().data1.data());
      stream_regs.M1ADDR =
          reinterpret_cast<std::uint32_t>(storage_.get().data2.data());
    }

    stream_regs.PADDR = reinterpret_cast<std::uint32_t>(periph_addr);

    // Interrupts configuration
    emb::mmio::read(stream_regs.SCFG)
        .set(DMA_SCFGx_DMEIEN | DMA_SCFGx_TXEIEN | DMA_SCFGx_TXCIEN)
        .write();
    set_irq_priority(stream_instance::irqn, conf.irq_priority);
  }

  memory_buffer_type const& data() const
  {
    return storage_.get();
  }

  // Returns a view over the buffer the DMA is NOT currently writing (the just
  // completed half). The CT (current target) bit selects the active buffer:
  // CT=1 -> DMA writes M1 (data2) -> data1 is complete; CT=0 -> data2 complete.
  std::span<typename memory_buffer_type::element_type const>
  completed_buffer() const
    requires(memory_buffer_type::double_buffer_mode)
  {
    using element = typename memory_buffer_type::element_type;
    auto const& b = storage_.get();
    return emb::mmio::test(stream_regs.SCFG, DMA_SCFGx_CTARG)
             ? std::span<element const>{b.data1.data(), b.data1.size()}
             : std::span<element const>{b.data2.data(), b.data2.size()};
  }

  void enable()
  {
    nvic::enable_irq(stream_instance::irqn);
    emb::mmio::read(stream_regs.SCFG).set(DMA_SCFGx_EN).write();
  }

  void ack_interrupt()
  {
    constexpr auto mask = detail::interrupt_clear_mask<stream_instance>();
    if constexpr (stream_instance::idx >= 4) {
      emb::mmio::clear_w1(dma_regs.HIFCLR, mask);
    }
    else {
      emb::mmio::clear_w1(dma_regs.LIFCLR, mask);
    }
  }
};

} // namespace apm32::f4::dma
