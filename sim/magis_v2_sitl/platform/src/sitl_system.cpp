/*
 * SITL replacement for firmware drivers/system.c (and SetSysClock from the
 * target's system_stm32f30x.c).
 *
 * Real hardware: micros()/millis() come from SysTick at 72 MHz, delay() busy-waits.
 * SITL: all three use the virtual clock sitl_time_us, which is advanced by the
 * lockstep loop in sitl_main.cpp. A busy-wait inside firmware code advances the
 * virtual clock by exactly the requested amount, so firmware timing logic sees
 * the same elapsed time it would on the MCU.
 */
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

extern "C" {
#include "platform.h"
#include "drivers/system.h"
#include "drivers/nvic.h"
}

#include "sitl_hal.h"

uint64_t sitl_time_us = 0;
int sitl_instance     = 0;

extern "C" void sitl_time_advance_us(uint32_t us) {
  sitl_time_us += us;
  // Keep the emulated UART flowing while firmware busy-waits.
  sitl_serial_poll();
}

extern "C" {

uint32_t cachedRccCsrValue = 0;

uint32_t micros(void) { return (uint32_t)sitl_time_us; }
uint32_t millis(void) { return (uint32_t)(sitl_time_us / 1000ULL); }

void delayMicroseconds(uint32_t us) { sitl_time_advance_us(us); }
void delay(uint32_t ms) {
  while (ms--) delayMicroseconds(1000);
}

void systemInit(void) {}
void enableGPIOPowerUsageAndNoiseReductions(void) {}
bool isMPUSoftReset(void) { return false; }

/* EXTI is only used for the MPU data-ready interrupt, which the firmware does
 * not depend on (gyro/acc are polled in imuUpdate()). Keep the registry so the
 * firmware's registration calls succeed. */
#ifndef EXTI_CALLBACK_HANDLER_COUNT
#define EXTI_CALLBACK_HANDLER_COUNT 1
#endif
static extiCallbackHandlerFunc *extiFns[EXTI_CALLBACK_HANDLER_COUNT];
void registerExtiCallbackHandler(IRQn_Type irqn, extiCallbackHandlerFunc *fn) {
  (void)irqn;
  for (auto &f : extiFns) if (!f) { f = fn; return; }
  failureMode(FAILURE_DEVELOPER);
}
void unregisterExtiCallbackHandler(IRQn_Type irqn, extiCallbackHandlerFunc *fn) {
  (void)irqn;
  for (auto &f : extiFns) if (f == fn) f = nullptr;
}

void failureMode(uint16_t mode) {
  sitl_log("FIRMWARE failureMode(0x%04x) — the real board would blink the failure LED pattern forever", mode);
  std::exit(10 + (mode & 0xff));
}

void systemReset(void) {
  sitl_log("firmware requested systemReset(); exiting (restart the SITL process to reboot)");
  std::exit(3);
}
void systemResetToBootloader(void) {
  sitl_log("firmware requested systemResetToBootloader(); exiting");
  std::exit(4);
}

/* target/PRIMUS_V5/system_stm32f30x.c: returns 1 if the external clock failed. */
uint32_t SetSysClock(void) { return 0; }

}  // extern "C"

extern "C" void sitl_log(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  std::fprintf(stderr, "[magis_sitl %d t=%.3f] ", sitl_instance, sitl_time_us / 1e6);
  std::vfprintf(stderr, fmt, ap);
  std::fputc('\n', stderr);
  va_end(ap);
}
