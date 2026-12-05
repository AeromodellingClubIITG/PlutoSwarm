/*
 * Internal interface between the SITL platform modules.
 * Not included by any firmware source.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- Virtual time ----------------
 * The firmware's micros()/millis() return this clock. It only advances when
 * the SITL steps the firmware (lockstep with Gazebo) or when firmware code
 * busy-waits with delay()/delayMicroseconds().
 */
extern uint64_t sitl_time_us;
void sitl_time_advance_us(uint32_t us);

/* ---------------- Simulator truth ----------------
 * Physical state of the vehicle supplied by the Gazebo bridge each physics
 * step. Body frame = SDF base_link = firmware sensor frame:
 * X forward, Y left, Z up (right-handed).
 */
typedef struct {
  bool valid;
  uint64_t sim_time_us;
  float gyro_rad_s[3];      /* body angular velocity, rad/s */
  float specific_force[3];  /* body specific force (accelerometer truth), m/s^2; +9.81 on Z at rest */
  float quat_wxyz[4];       /* orientation, body -> world */
  float pos_m[3];           /* world position, m (Z up) */
  float vel_m_s[3];         /* world velocity, m/s */
  float vbat_v;             /* battery terminal voltage, V */
  float current_a;          /* battery current, A */
  uint64_t tof_stamp_us;
  uint16_t tof_range_mm;
} sitl_truth_t;

extern sitl_truth_t sitl_truth;

/* ---------------- Parameters (sensor noise etc.) ---------------- */
typedef struct {
  /* ICM-20948 */
  float gyro_noise_dps;       /* white noise std-dev per sample, deg/s */
  float gyro_bias_dps[3];     /* constant bias, deg/s */
  float accel_noise_g;        /* white noise std-dev per sample, g */
  float accel_bias_g[3];
  /* AK09916 */
  float mag_noise_ut;
  float mag_world_ut[3];      /* Earth field in the Gazebo world frame, uT */
  /* ICP-10111 */
  float baro_noise_pa;
  float baro_ground_msl_m;    /* altitude of world z=0 above mean sea level */
  float baro_temp_c;
  /* INA219 */
  float vbat_noise_v;
  /* misc */
  uint32_t rng_seed;
  bool  fail_imu;             /* test hooks: make a device stop responding */
  bool  fail_baro;
  bool  fail_mag;
  /* slow error processes (noise profiles, doc 04): applied in the simulated chips, firmware untouched */
  float gyro_bias_rw_dps;     /* gyro bias random walk, deg/s per sqrt(s) */
  float accel_bias_rw_g;      /* accel bias random walk, g per sqrt(s) */
  float baro_drift_rw_m;      /* baro altitude-equivalent random walk, m per sqrt(s) */
  float baro_ground_bias_m;   /* prop-wash altitude error at the ground with hover thrust, m */
  float baro_ground_scale_m;  /* ... decaying as exp(-height / scale) */
} sitl_params_t;

extern sitl_params_t sitl_params;
bool sitl_params_load(const char *path);   /* "key: value" file; returns false on error */

float sitl_randn(void);                    /* standard normal sample */

/* ---------------- Motor outputs ---------------- */
#define SITL_MAX_MOTORS 8
extern uint16_t sitl_motor_value[SITL_MAX_MOTORS];  /* value passed to pwmWriteMotor (1000..2000) */
extern float    sitl_motor_duty[SITL_MAX_MOTORS];   /* resulting brushed PWM duty 0..1 */
extern uint8_t  sitl_motor_count;

/* ---------------- Serial (ESP emulation) ---------------- */
bool sitl_serial_tcp_init(uint16_t port);
void sitl_serial_poll(void);                /* move bytes socket <-> UART at the configured baud */

/* ---------------- EEPROM / flash ---------------- */
bool sitl_flash_init(const char *eeprom_path, uint32_t uid_seed);

/* ---------------- Logging ---------------- */
extern int sitl_instance;
void sitl_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#ifdef __cplusplus
}
#endif
