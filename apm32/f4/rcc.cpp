#include <apm32/f4/rcc.hpp>

#include <apm32/f4/flash.hpp>

#include <emb/mmio2.hpp>

namespace apm32::f4::rcc {

void init_clock()
{
  using C = clock_config;

  // Enable HSE if it is required as SYSCLK source or PLL input
  if constexpr (C::sysclk_src == sysclk_src::hse
                || (C::sysclk_src == sysclk_src::pll
                    && C::pll_src == pll_src::hse)) {
    emb::mmio2::read(RCM->CTRL).set(RCM_CTRL_HSEEN).write();
    while (!emb::mmio2::test(RCM->CTRL, RCM_CTRL_HSERDYFLG)) {}
  }
  // HSI is enabled by hardware after reset

  // Enable PMU clock and select voltage regulator scale 1
  // (required for SYSCLK > 144 MHz; safe at any frequency)
  emb::mmio2::read(RCM->APB1CLKEN).set(RCM_APB1CLKEN_PMUEN).write();
  emb::mmio2::read(PMU->CTRL).set(PMU_CTRL_VOSSEL).write();

  // Configure bus prescalers
  emb::mmio2::read(RCM->CFG).modify({RCM_CFG_AHBPSC, C::ahb_div}).write();
  emb::mmio2::read(RCM->CFG).modify({RCM_CFG_APB2PSC, C::apb2_div}).write();
  emb::mmio2::read(RCM->CFG).modify({RCM_CFG_APB1PSC, C::apb1_div}).write();

  // Configure and enable PLL when selected as SYSCLK source
  if constexpr (C::sysclk_src == sysclk_src::pll) {
    emb::mmio2::read(RCM->PLL1CFG)
        .modify({{RCM_PLL1CFG_PLLB, pllb_div()},
                 {RCM_PLL1CFG_PLL1A, C::pll1a_mult},
                 {RCM_PLL1CFG_PLL1C, C::pll1c_div},
                 {RCM_PLL1CFG_PLLD, C::plld_div},
                 {RCM_PLL1CFG_PLL1CLKS, C::pll_src}})
        .write();
    emb::mmio2::read(RCM->CTRL).set(RCM_CTRL_PLL1EN).write();
    while (!emb::mmio2::test(RCM->CTRL, RCM_CTRL_PLL1RDYFLG)) {}
  }

  // Set Flash wait states based on the target HCLK frequency
  constexpr auto wait_states =
      flash::wait_states(hclk_frequency<std::uint64_t>());
  emb::mmio2::read(FLASH->ACCTRL)
      .modify({FLASH_ACCTRL_WAITP, wait_states})
      .write();

  // Switch SYSCLK to the configured source
  constexpr auto sclk_field = static_cast<std::uint32_t>(C::sysclk_src);
  emb::mmio2::read(RCM->CFG).modify({RCM_CFG_SCLKSEL, sclk_field}).write();
  while (emb::mmio2::read(RCM->CFG, RCM_CFG_SCLKSELSTS) != sclk_field) {}

  // Sync the runtime SystemCoreClock variable from configured registers
  SystemCoreClockUpdate();
}

reset_flags read_reset_flags()
{
  return {
      .brownout = emb::mmio2::test(RCM->CSTS, RCM_CSTS_BORRSTFLG),
      .pin = emb::mmio2::test(RCM->CSTS, RCM_CSTS_PINRSTFLG),
      .power_on = emb::mmio2::test(RCM->CSTS, RCM_CSTS_PODRSTFLG),
      .software = emb::mmio2::test(RCM->CSTS, RCM_CSTS_SWRSTFLG),
      .iwdt = emb::mmio2::test(RCM->CSTS, RCM_CSTS_IWDTRSTFLG),
      .wwdt = emb::mmio2::test(RCM->CSTS, RCM_CSTS_WWDTRSTFLG),
      .low_power = emb::mmio2::test(RCM->CSTS, RCM_CSTS_LPWRRSTFLG),
  };
}

void clear_reset_flags()
{
  emb::mmio2::read(RCM->CSTS).set(RCM_CSTS_RSTFLGCLR).write();
}

} // namespace apm32::f4::rcc
