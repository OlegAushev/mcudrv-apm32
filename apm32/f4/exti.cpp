#include <apm32/f4/exti.hpp>

#include <emb/mmio2.hpp>

namespace apm32::f4::exti {

namespace {

void enable_clock()
{
  emb::mmio2::read(RCM->APB2CLKEN).set(RCM_APB2CLKEN_SYSCFGEN).write();
}

bool clock_enabled = false;

} // namespace

void configure(line l, mode m, trigger_edge edge)
{
  if (!clock_enabled) {
    enable_clock();
    clock_enabled = true;
  }

  // set interrupt or event mask
  auto& mask_reg = m == mode::interrupt ? EINT->IMASK : EINT->EMASK;
  detail::update_lines(mask_reg, l, true);

  // set trigger edge
  bool const both = edge == trigger_edge::both;
  detail::update_lines(EINT->RTEN, l, edge == trigger_edge::rising || both);
  detail::update_lines(EINT->FTEN, l, edge == trigger_edge::falling || both);
}

} // namespace apm32::f4::exti
