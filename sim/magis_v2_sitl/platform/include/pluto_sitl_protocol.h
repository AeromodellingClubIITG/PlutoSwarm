/*
 * Lockstep protocol between the Gazebo bridge plugin (pluto_gz_sim) and one
 * magis_sitl process. Shared by both sides (32-bit SITL, 64-bit Gazebo), so
 * only fixed-width types and packed structs are used. Little-endian host.
 *
 * Transport: TCP, magis_sitl listens on its --sim-port, the plugin connects.
 * Every physics step:
 *   plugin -> sitl : PlutoSitlSensorPacket (state at the start of the step)
 *   sitl  -> plugin: PlutoSitlMotorPacket  (after advancing firmware time by dt_us)
 * The plugin waits for the reply before letting physics continue (lockstep),
 * so firmware time is always simulation time, regardless of real-time factor.
 */
#pragma once
#include <stdint.h>

#define PLUTO_SITL_PROTOCOL_VERSION 2u
#define PLUTO_SITL_SENSOR_MAGIC 0x53534C50u /* "PLSS" */
#define PLUTO_SITL_MOTOR_MAGIC  0x4D534C50u /* "PLSM" */
#define PLUTO_SITL_MAX_MOTORS 4

#pragma pack(push, 1)
typedef struct {
  uint32_t magic;           /* PLUTO_SITL_SENSOR_MAGIC */
  uint32_t version;         /* PLUTO_SITL_PROTOCOL_VERSION */
  uint32_t seq;
  uint32_t dt_us;           /* how far to advance firmware time for this step */
  uint64_t sim_time_us;     /* simulation time at the start of the step */
  float gyro_rad_s[3];      /* body angular velocity (body = base_link: X fwd, Y left, Z up) */
  float specific_force[3];  /* body specific force, m/s^2 (+9.81 on Z at rest) */
  float quat_wxyz[4];       /* orientation body -> world */
  float pos_m[3];           /* world position, m */
  float vel_m_s[3];         /* world velocity, m/s */
  float vbat_v;             /* battery terminal voltage, V */
  float current_a;          /* battery current, A */
  uint32_t flags;           /* reserved */
  uint64_t tof_stamp_us;    /* Gazebo range sample time */
  uint16_t tof_range_mm;    /* zero for invalid, stale, or disabled */
} PlutoSitlSensorPacket;

typedef struct {
  uint32_t magic;           /* PLUTO_SITL_MOTOR_MAGIC */
  uint32_t version;
  uint32_t seq;             /* echoes the sensor packet */
  uint32_t flags;           /* bit0 armed, bit1 angle mode, bit2 baro (alt hold) mode, bit3 failsafe, bit4 rx link */
  uint64_t fw_time_us;      /* firmware micros() after the step (64-bit) */
  uint16_t motor_value[PLUTO_SITL_MAX_MOTORS]; /* pwmWriteMotor() value, firmware mixer order */
  float motor_duty[PLUTO_SITL_MAX_MOTORS];     /* brushed PWM duty 0..1, firmware mixer order */
} PlutoSitlMotorPacket;
#pragma pack(pop)

#define PLUTO_SITL_FLAG_ARMED    (1u << 0)
#define PLUTO_SITL_FLAG_ANGLE    (1u << 1)
#define PLUTO_SITL_FLAG_BARO     (1u << 2)
#define PLUTO_SITL_FLAG_FAILSAFE (1u << 3)
#define PLUTO_SITL_FLAG_RX_LINK  (1u << 4) /* firmware failsafe sees a valid RC link */
