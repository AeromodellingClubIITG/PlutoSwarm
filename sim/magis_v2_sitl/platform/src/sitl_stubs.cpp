/*
 * SITL stand-ins for peripherals that are not fitted / not enabled on the
 * PRIMUS_V5 build but whose symbols are referenced by firmware code that is
 * compiled unmodified (user API, OLED page code, optional ranging/flow code).
 *
 *  - VL53L0X ToF: the optional firmware build reads Gazebo range samples at the driver boundary.
 *  - PAW3903 optical flow: OPTIC_FLOW is not defined for PRIMUS_V5; only the
 *    shared state variables are needed.
 *  - UG-2864 OLED: not fitted; the display calls are no-ops.
 *  - SPI bus: only used by the M25P16 dataflash and SPI user API.
 *  - M25P16 2 MiB SPI dataflash (USE_FLASH_M25P16): emulated in RAM so that
 *    flashfs works (blackbox is disabled on PRIMUS_V5).
 *  - User-API ADC (APIAdcInit): no external ADC pins in simulation.
 */
#include <cstring>

extern "C" {
#include "platform.h"
#include "drivers/flash.h"
#include "drivers/flash_m25p16.h"
#include "drivers/bus_spi.h"
}
#include "drivers/ranging_vl53l0x.h"

#include "sitl_hal.h"

// ---- VL53L0X ----
uint16_t NewSensorRange = 0;
void LaserSensor::init() {}
void LaserSensor::setAddress(uint8_t) {}
int16_t LaserSensor::startRanging() { return -1; }

#ifdef LASER_TOF
bool isTofDataNewflag = false;
namespace {
uint32_t tof_sequence = 0;
uint64_t tof_stamp_us = 0;
bool tof_was_valid = false;
}

uint16_t plutoTofRangeMm() {
  const auto now = sitl_truth.sim_time_us;
  const auto stamp = sitl_truth.tof_stamp_us;
  return stamp <= now && now - stamp <= 150000 ? sitl_truth.tof_range_mm : 0;
}

uint32_t plutoTofSampleSequence() { return tof_sequence; }

void ranging_init() {}

void getRange() {
  const auto stamp = sitl_truth.tof_stamp_us;
  if (stamp == tof_stamp_us) return;
  tof_stamp_us = stamp;
  ++tof_sequence;
  const uint16_t mm = plutoTofRangeMm();
  isTofDataNewflag = mm != 0;
  if (mm) NewSensorRange = tof_was_valid ? (9 * NewSensorRange + mm) / 10 : mm;
  tof_was_valid = mm != 0;
}

bool isOutofRange() { return plutoTofRangeMm() == 0; }
bool isTofDataNew() { return isTofDataNewflag && !isOutofRange(); }
#endif

// ---- PAW3903 optical flow (absent) ----
extern "C" {
float bodyRate[2] = {0.0f, 0.0f};
float flowRate[2] = {0.0f, 0.0f};
uint32_t last_opticflow_update_ms = 0;
}

// ---- OLED (absent) ----
extern "C" {
extern const uint8_t multiWiiFont[][5];
const uint8_t multiWiiFont[][5] = {{0, 0, 0, 0, 0}};
bool ug2864hsweg01InitI2C(void) { return false; }
void i2c_OLED_clear_display_quick(void) {}
void i2c_OLED_send_changed_bytes(uint8_t *, uint8_t *, int) {}
void i2c_OLED_send_string(const char *) {}
void i2c_OLED_set_xy(uint8_t, uint8_t) {}
}

// ---- User API ADC ----
void APIAdcInit(void) {}

// ---- SPI + M25P16 dataflash (RAM) ----
namespace {
constexpr uint32_t kPageSize       = 256;
constexpr uint32_t kPagesPerSector = 256;
constexpr uint32_t kSectors        = 32;  // 32 x 64 KiB = 2 MiB (M25P16)
uint8_t *g_flash                   = nullptr;
uint32_t g_prog_addr               = 0;
flashGeometry_t g_geom             = {kSectors, kPagesPerSector, kPageSize, kPageSize * kPagesPerSector, kSectors * kPagesPerSector * kPageSize};
}  // namespace

extern "C" {
bool spiInit(SPI_TypeDef *instance) { (void)instance; return true; }

bool m25p16_init() {
  if (!g_flash) {
    g_flash = new uint8_t[g_geom.totalSize];
    std::memset(g_flash, 0xFF, g_geom.totalSize);
  }
  return true;
}
void m25p16_eraseSector(uint32_t address) {
  uint32_t s = address / g_geom.sectorSize;
  if (g_flash && s < kSectors) std::memset(g_flash + s * g_geom.sectorSize, 0xFF, g_geom.sectorSize);
}
void m25p16_eraseCompletely() { if (g_flash) std::memset(g_flash, 0xFF, g_geom.totalSize); }
void m25p16_pageProgramBegin(uint32_t address) { g_prog_addr = address; }
void m25p16_pageProgramContinue(const uint8_t *data, int length) {
  for (int i = 0; i < length && g_flash; ++i) {
    uint32_t a = g_prog_addr + i;
    if (a < g_geom.totalSize) g_flash[a] &= data[i];
  }
  g_prog_addr += length;
}
void m25p16_pageProgramFinish() {}
int m25p16_readBytes(uint32_t address, uint8_t *buffer, int length) {
  if (!g_flash || address >= g_geom.totalSize) return 0;
  if (address + length > g_geom.totalSize) length = g_geom.totalSize - address;
  std::memcpy(buffer, g_flash + address, length);
  return length;
}
bool m25p16_isReady() { return true; }
const flashGeometry_t *m25p16_getGeometry() { return &g_geom; }
}
