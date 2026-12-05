/*
 * SITL emulation of the STM32F303 internal flash used by the firmware's
 * config "EEPROM", and of the chip unique-ID registers.
 *
 * config.cpp reads/writes the config at the absolute address
 * CONFIG_START_FLASH_ADDRESS = 0x08000000 + 256 KiB - 4 KiB = 0x0803F000,
 * and serial_msp.cpp reads the UID at 0x1FFFF7AC..0x1FFFF7B4. The firmware is
 * compiled unmodified, so the SITL maps host memory at exactly those
 * addresses (the binary is 32-bit, non-PIE, text placed at 0x10000000).
 *
 * The config region is backed by a per-drone file, so settings written with
 * MSP_EEPROM_WRITE (e.g. accelerometer trims) persist across SITL restarts,
 * like the real flash.
 */
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "sitl_stm32.h"
#include "sitl_hal.h"

static constexpr uint32_t kFlashBase       = 0x08000000u;
static constexpr uint32_t kFlashSize       = 256u * 1024u;   // FLASH_SIZE=256
static constexpr uint32_t kFlashPageSize   = 0x800u;         // STM32F303 page
static constexpr uint32_t kConfigReserve   = 0x1000u;        // FLASH_TO_RESERVE_FOR_CONFIG (FLASH_SIZE > 128)
static constexpr uint32_t kConfigStart     = kFlashBase + kFlashSize - kConfigReserve;  // 0x0803F000
static constexpr uint32_t kUidPage         = 0x1FFFF000u;
static constexpr uint32_t kUidOffset       = 0x7ACu;

static uint8_t *g_config = nullptr;
static bool g_unlocked   = false;

static void *map_fixed(uint32_t addr, size_t len, int fd) {
  int flags = MAP_FIXED_NOREPLACE | (fd >= 0 ? MAP_SHARED : (MAP_PRIVATE | MAP_ANONYMOUS));
  void *p   = mmap(reinterpret_cast<void *>(static_cast<uintptr_t>(addr)), len, PROT_READ | PROT_WRITE, flags, fd, 0);
  if (p == MAP_FAILED || p != reinterpret_cast<void *>(static_cast<uintptr_t>(addr))) {
    sitl_log("mmap at 0x%08x failed: %s", addr, std::strerror(errno));
    return nullptr;
  }
  return p;
}

extern "C" bool sitl_flash_init(const char *eeprom_path, uint32_t uid_seed) {
  int fd = open(eeprom_path, O_RDWR | O_CREAT, 0644);
  if (fd < 0) {
    sitl_log("cannot open EEPROM file %s: %s", eeprom_path, std::strerror(errno));
    return false;
  }
  struct stat st {};
  fstat(fd, &st);
  bool fresh = st.st_size < static_cast<off_t>(kConfigReserve);
  if (ftruncate(fd, kConfigReserve) != 0) {
    sitl_log("ftruncate failed: %s", std::strerror(errno));
    close(fd);
    return false;
  }
  g_config = static_cast<uint8_t *>(map_fixed(kConfigStart, kConfigReserve, fd));
  close(fd);
  if (!g_config) return false;
  if (fresh) std::memset(g_config, 0xFF, kConfigReserve);  // erased flash
  sitl_log("EEPROM: %s (%s) mapped at 0x%08x", eeprom_path, fresh ? "new, erased" : "existing", kConfigStart);

  auto *uid = static_cast<uint8_t *>(map_fixed(kUidPage, 0x1000, -1));
  if (!uid) return false;
  uint32_t ids[3] = {0x50534954u /* 'PSIT' */, 0x4C000000u | (uid_seed & 0xFFFFFFu), 0x0503F000u ^ uid_seed};
  std::memcpy(uid + kUidOffset, ids, sizeof(ids));
  return true;
}

static bool in_config(uint32_t addr, uint32_t len) {
  return g_config && addr >= kConfigStart && addr + len <= kConfigStart + kConfigReserve;
}

extern "C" {

void FLASH_Unlock(void) { g_unlocked = true; }
void FLASH_Lock(void) { g_unlocked = false; msync(g_config, kConfigReserve, MS_ASYNC); }
void FLASH_ClearFlag(uint32_t) {}

FLASH_Status FLASH_ErasePage(uint32_t addr) {
  if (!g_unlocked) return FLASH_ERROR_WRP;
  uint32_t page = addr & ~(kFlashPageSize - 1);
  if (!in_config(page, kFlashPageSize)) {
    sitl_log("FLASH_ErasePage(0x%08x) outside emulated config area", addr);
    return FLASH_ERROR_PROGRAM;
  }
  std::memset(g_config + (page - kConfigStart), 0xFF, kFlashPageSize);
  return FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramWord(uint32_t addr, uint32_t data) {
  if (!g_unlocked) return FLASH_ERROR_WRP;
  if (!in_config(addr, 4) || (addr & 3)) return FLASH_ERROR_PROGRAM;
  uint32_t cur;
  std::memcpy(&cur, g_config + (addr - kConfigStart), 4);
  // NOR flash can only clear bits; programming a non-erased word fails on the MCU.
  if ((cur & data) != data && cur != 0xFFFFFFFFu) return FLASH_ERROR_PROGRAM;
  std::memcpy(g_config + (addr - kConfigStart), &data, 4);
  return FLASH_COMPLETE;
}

}  // extern "C"
