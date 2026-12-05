/*
 * SITL replacement for the motor PWM / timer drivers
 * (firmware drivers/pwm_mapping.cpp, pwm_output.cpp, timer*.c, pwm_rx.cpp).
 *
 * The firmware mixer calls pwmWriteMotor(index, value) with value in
 * [mincommand=1000 .. maxthrottle=2000]. On Primus V5 (BRUSHED_MOTORS) the real
 * driver programs the timer compare register as
 *     ccr = (value - 1000) * period / 1000,  period = 20 MHz / 20 kHz = 1000
 * i.e. duty = ccr / period, 0.1 % resolution. This file reproduces that
 * arithmetic exactly (including integer wrap-around for value < 1000, where
 * the compare value exceeds the period and the output saturates at 100 %),
 * and exposes the resulting duty to the Gazebo bridge.
 *
 * Motor index order is the firmware mixer order (mixerQuadX):
 *   0 REAR_R, 1 FRONT_R, 2 REAR_L, 3 FRONT_L
 */
#include <cstring>

extern "C" {
#include "platform.h"
#include "drivers/gpio.h"
#include "drivers/timer.h"
#include "drivers/pwm_mapping.h"
#include "drivers/pwm_output.h"
#include "drivers/pwm_rx.h"
}

#include "sitl_hal.h"

uint16_t sitl_motor_value[SITL_MAX_MOTORS];
float sitl_motor_duty[SITL_MAX_MOTORS];
uint8_t sitl_motor_count = 0;

namespace {
constexpr uint32_t kBrushedTimerHz = PWM_BRUSHED_TIMER_MHZ * 1000000u;
uint32_t g_period = 1000;
pwmOutputConfiguration_t g_cfg;
timCCR_t g_user_ccr[4];
pwmOutputPort_t g_user_ports[4];
int g_user_ports_used = 0;
}  // namespace

extern "C" {

pwmOutputConfiguration_t *pwmInit(drv_pwm_config_t *init) {
  std::memset(&g_cfg, 0, sizeof(g_cfg));
  uint32_t rate = init->motorPwmRate ? init->motorPwmRate : 20000;
  g_period      = kBrushedTimerHz / rate;
  // Quad mixer on Primus V5: the first four mapped outputs (PWM1..PWM4, TIM2) drive M1..M4.
  g_cfg.motorCount = 4;
  sitl_motor_count = 4;
  for (int i = 0; i < SITL_MAX_MOTORS; ++i) { sitl_motor_value[i] = 1000; sitl_motor_duty[i] = 0.0f; }
  sitl_log("pwmInit: brushed motors, %u Hz PWM, period %u counts (%.1f%% resolution)", rate, g_period, 100.0 / g_period);
  return &g_cfg;
}

void pwmWriteMotor(uint8_t index, uint16_t value) {
  if (index >= SITL_MAX_MOTORS) return;
  // Same expression and types as pwmWriteBrushed(): int arithmetic stored into a 32-bit CCR.
  timCCR_t ccr = (value - 1000) * g_period / 1000;
  sitl_motor_value[index] = value;
  sitl_motor_duty[index]  = (ccr >= g_period) ? 1.0f : static_cast<float>(ccr) / static_cast<float>(g_period);
}

void pwmShutdownPulsesForAllMotors(uint8_t motorCount) {
  for (uint8_t i = 0; i < motorCount && i < SITL_MAX_MOTORS; ++i) sitl_motor_duty[i] = 0.0f;
}
void pwmCompleteOneshotMotorUpdate(uint8_t motorCount) { (void)motorCount; }

// Used by the user-code Motor API (API-Src/Motor.cpp) for the two auxiliary
// motor outputs. Kept functional so the API does not crash; not connected to Gazebo.
pwmOutputPort_t *pwmOutConfig(const timerHardware_t *timerHardware, uint8_t mhz, uint16_t period, uint16_t value) {
  (void)timerHardware; (void)mhz;
  if (g_user_ports_used >= 4) return &g_user_ports[3];
  pwmOutputPort_t *p = &g_user_ports[g_user_ports_used];
  p->ccr    = &g_user_ccr[g_user_ports_used];
  *p->ccr   = value;
  p->tim    = nullptr;
  p->period = period;
  p->pwmWritePtr = nullptr;
  g_user_ports_used++;
  return p;
}

void timerInit(void) {}
void timerStart(void) {}
void timerDataConfiguration(void) {}

// RC input over PPM / parallel PWM is not used (Rx_ESP mode: RX over MSP).
void pwmRxInit(inputFilteringMode_e mode) { (void)mode; }
uint16_t pwmRead(uint8_t channel) { (void)channel; return 0; }
uint16_t ppmRead(uint8_t channel) { (void)channel; return 0; }
bool isPPMDataBeingReceived(void) { return false; }
bool isPWMDataBeingReceived(void) { return false; }
void resetPPMDataReceivedState(void) {}

}  // extern "C"
