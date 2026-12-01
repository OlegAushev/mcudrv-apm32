#include <apm32/f4/flash.hpp>

#include <emb/expected.hpp>
#include <emb/mmio2.hpp>
#include <emb/scope.hpp>

namespace apm32::f4::flash {

namespace {

bool locked()
{
  return emb::mmio2::test(FLASH->CTRL, FLASH_CTRL_LOCK);
}

std::expected<void, error> unlock()
{
  constexpr std::uint32_t key1 = 0x45670123;
  constexpr std::uint32_t key2 = 0xCDEF89AB;

  if (!locked()) {
    return {};
  }

  FLASH->KEY = key1;
  FLASH->KEY = key2;

  if (locked()) {
    // A wrong key sequence locks CTRL until reset.
    // Do not retry unlock after this.
    return std::unexpected(error::locked);
  }

  return {};
}

void lock()
{
  emb::mmio2::read(FLASH->CTRL).set(FLASH_CTRL_LOCK).write();
}

bool busy()
{
  return emb::mmio2::test(FLASH->STS, FLASH_STS_BUSY);
}

constexpr auto sts_errors = FLASH_STS_WPROTERR
                          | FLASH_STS_PGALGERR
                          | FLASH_STS_PGPRLERR
                          | FLASH_STS_PGSEQERR
                          | FLASH_STS_OPRERR;

void clear_errors()
{
  emb::mmio2::clear_w1(FLASH->STS, sts_errors);
}

std::expected<void, error> check_errors()
{
  std::uint32_t const sts = FLASH->STS;

  if (!emb::mmio2::test_any(sts, sts_errors)) {
    return {};
  }

  if (emb::mmio2::test(sts, FLASH_STS_WPROTERR)) {
    return std::unexpected(error::write_protection);
  }
  else if (emb::mmio2::test(sts, FLASH_STS_PGALGERR)) {
    return std::unexpected(error::programming_alignment);
  }
  else if (emb::mmio2::test(sts, FLASH_STS_PGPRLERR)) {
    return std::unexpected(error::programming_parallelism);
  }
  else if (emb::mmio2::test(sts, FLASH_STS_PGSEQERR)) {
    return std::unexpected(error::programming_sequence);
  }
  else {
    return std::unexpected(error::operation);
  }
}

// Programming keeps the data cache coherent, erasing does not: after a
// sector erase the caches may still hold its old contents, so flush both.
// The reset bits may only be set while the corresponding cache is disabled.
void reset_caches()
{
  auto const acctrl = emb::mmio2::read(FLASH->ACCTRL);

  emb::mmio2::read(FLASH->ACCTRL)
      .clear(FLASH_ACCTRL_ICACHEEN | FLASH_ACCTRL_DCACHEEN)
      .write();

  emb::mmio2::read(FLASH->ACCTRL)
      .set(FLASH_ACCTRL_ICACHERST | FLASH_ACCTRL_DCACHERST)
      .write();

  emb::mmio2::read(FLASH->ACCTRL)
      .clear(FLASH_ACCTRL_ICACHERST | FLASH_ACCTRL_DCACHERST)
      .write();

  acctrl.write();
}

} // namespace

std::expected<void, error> erase_sector(sector s)
{
  EMB_TRY(unlock());
  auto relock = emb::scope_exit([] { lock(); });

  while (busy()) {}
  clear_errors();

  static_assert(emb::mmio2::field_update<std::uint32_t>::valid(FLASH_CTRL_SNUM,
                                                               sector::_11));
  emb::mmio2::read(FLASH->CTRL)
      .modify({FLASH_CTRL_PGSIZE, program_size::_8})
      .set(FLASH_CTRL_SERS)
      .modify({emb::mmio2::unchecked, FLASH_CTRL_SNUM, s})
      .write();
  emb::mmio2::read(FLASH->CTRL).set(FLASH_CTRL_START).write();

  while (busy()) {}
  emb::mmio2::read(FLASH->CTRL).clear(FLASH_CTRL_SERS).write();

  reset_caches();

  return check_errors();
}

std::expected<void, error> write(std::uintptr_t addr,
                                 std::span<std::byte const> data)
{
  EMB_TRY(unlock());
  auto relock = emb::scope_exit([] { lock(); });

  while (busy()) {}
  clear_errors();

  emb::mmio2::read(FLASH->CTRL)
      .modify({FLASH_CTRL_PGSIZE, program_size::_8})
      .write();
  emb::mmio2::read(FLASH->CTRL).set(FLASH_CTRL_PG).write();
  auto unprogram = emb::scope_exit(
      [] { emb::mmio2::read(FLASH->CTRL).clear(FLASH_CTRL_PG).write(); });

  auto* dst = reinterpret_cast<std::byte volatile*>(addr);
  for (std::byte b : data) {
    *dst++ = b;
    // Drain the write buffer so BUSY is observed set before the first poll.
    __DSB();
    while (busy()) {}
    EMB_TRY(check_errors());
  }

  return {};
}

std::expected<void, error> write_byte(std::uintptr_t addr, std::byte b)
{
  return write(addr, {&b, 1});
}

} // namespace apm32::f4::flash
