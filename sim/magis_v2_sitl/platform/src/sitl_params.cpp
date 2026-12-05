/*
 * SITL sensor-model parameters. Defaults are datasheet typicals / estimates
 * (see docs/magis_v2_sitl.md); override with --params <file> using
 * "key: value" lines (vectors as "a, b, c"). '#' starts a comment.
 */
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>

#include "sitl_hal.h"

sitl_params_t sitl_params = {
    /* gyro_noise_dps  */ 0.015f,           /* ICM-20948 rate noise density, dps/sqrt(Hz) */
    /* gyro_bias_dps   */ {0.0f, 0.0f, 0.0f},
    /* accel_noise_g   */ 230e-6f,          /* ICM-20948 accel noise density, g/sqrt(Hz) */
    /* accel_bias_g    */ {0.0f, 0.0f, 0.0f},
    /* mag_noise_ut    */ 0.3f,
    /* mag_world_ut    */ {37.5f, 0.0f, -28.3f}, /* ; world +X = magnetic north */
    /* baro_noise_pa   */ 1.6f,             /* ICP-10111 normal mode */
    /* baro_ground_msl */ 55.0f,
    /* baro_temp_c     */ 30.0f,
    /* vbat_noise_v    */ 0.004f,
    /* rng_seed        */ 1u,
    /* fail_imu        */ false,
    /* fail_baro       */ false,
    /* fail_mag        */ false,
    /* gyro_bias_rw_dps   */ 0.0f,
    /* accel_bias_rw_g    */ 0.0f,
    /* baro_drift_rw_m    */ 0.0f,
    /* baro_ground_bias_m */ 0.0f,
    /* baro_ground_scale_m*/ 0.3f,
};

sitl_truth_t sitl_truth = {};

static std::mt19937 g_rng(1u);
static std::normal_distribution<float> g_norm(0.0f, 1.0f);

extern "C" float sitl_randn(void) { return g_norm(g_rng); }

static int parse_floats(const char *s, float *out, int n) {
  int k = 0;
  while (*s && k < n) {
    char *end;
    float v = std::strtof(s, &end);
    if (end == s) { ++s; continue; }
    out[k++] = v;
    s = end;
  }
  return k;
}

extern "C" bool sitl_params_load(const char *path) {
  if (path && *path) {
    FILE *f = std::fopen(path, "r");
    if (!f) { sitl_log("cannot open params file %s", path); return false; }
    char line[512];
    while (std::fgets(line, sizeof(line), f)) {
      char *hash = std::strchr(line, '#');
      if (hash) *hash = 0;
      char *colon = std::strchr(line, ':');
      if (!colon) continue;
      *colon = 0;
      std::string key(line);
      key.erase(0, key.find_first_not_of(" \t"));
      key.erase(key.find_last_not_of(" \t") + 1);
      const char *val = colon + 1;
      auto &p = sitl_params;
      if (key == "gyro_noise_dps") parse_floats(val, &p.gyro_noise_dps, 1);
      else if (key == "gyro_bias_dps") parse_floats(val, p.gyro_bias_dps, 3);
      else if (key == "accel_noise_g") parse_floats(val, &p.accel_noise_g, 1);
      else if (key == "accel_bias_g") parse_floats(val, p.accel_bias_g, 3);
      else if (key == "mag_noise_ut") parse_floats(val, &p.mag_noise_ut, 1);
      else if (key == "mag_world_ut") parse_floats(val, p.mag_world_ut, 3);
      else if (key == "baro_noise_pa") parse_floats(val, &p.baro_noise_pa, 1);
      else if (key == "baro_ground_msl_m") parse_floats(val, &p.baro_ground_msl_m, 1);
      else if (key == "baro_temp_c") parse_floats(val, &p.baro_temp_c, 1);
      else if (key == "vbat_noise_v") parse_floats(val, &p.vbat_noise_v, 1);
      else if (key == "gyro_bias_rw_dps") parse_floats(val, &p.gyro_bias_rw_dps, 1);
      else if (key == "accel_bias_rw_g") parse_floats(val, &p.accel_bias_rw_g, 1);
      else if (key == "baro_drift_rw_m") parse_floats(val, &p.baro_drift_rw_m, 1);
      else if (key == "baro_ground_bias_m") parse_floats(val, &p.baro_ground_bias_m, 1);
      else if (key == "baro_ground_scale_m") parse_floats(val, &p.baro_ground_scale_m, 1);
      else if (key == "rng_seed") p.rng_seed = static_cast<uint32_t>(std::strtoul(val, nullptr, 10));
      else if (key.empty()) {}
      else sitl_log("params: ignoring unknown key '%s'", key.c_str());
    }
    std::fclose(f);
    sitl_log("params loaded from %s", path);
  }
  g_rng.seed(sitl_params.rng_seed);
  return true;
}
