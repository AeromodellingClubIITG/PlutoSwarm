/*
 * SITL replacement for the I2C bus driver (firmware drivers/bus_i2c_stm32f30x.c)
 * plus register-level models of the Primus V5 I2C devices.
 *
 * The REAL firmware sensor drivers (accgyro_mpu.cpp, accgyro_icm20948.cpp,
 * compass_ak09916.cpp, barometer_icp10111.cpp, ina219.c) are compiled
 * unmodified and talk to these models through the normal i2cRead()/i2cWrite()
 * API. Each model answers with raw register bytes in the same format, full
 * scale, byte order and timing as the physical chip, so every driver quirk
 * (gyro scale 1/131 vs FS +-2000 dps, ICP temperature freeze, AK09916 single
 * measurement handshake, INA219 integer mV truncation, ...) is preserved.
 *
 *   0x68  ICM-20948  accel + gyro (banked registers, FS + DLPF from config regs)
 *   0x0C  AK09916    magnetometer (visible only when ICM-20948 bypass is enabled)
 *   0x63  ICP-10111  barometer (command protocol, OTP, conversion time)
 *   0x40  INA219     bus / shunt voltage
 * Any other address NACKs (OLED, VL53L0X/L1X, SC18IS602B are not fitted / not
 * enabled on the PRIMUS_V5 build).
 */
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

extern "C" {
#include "platform.h"
#include "drivers/bus_i2c.h"
}

#include "sitl_hal.h"

namespace {

constexpr double kG = 9.80665;
constexpr double kPi = 3.14159265358979323846;

// I2C bus time per transferred byte at 400 kHz (9 clocks per byte) plus a start/address overhead.
constexpr uint32_t kI2cByteUs  = 23;
constexpr uint32_t kI2cStartUs = 25;
uint16_t g_i2c_errors          = 0;

void bus_time(int bytes) { sitl_time_advance_us(kI2cStartUs + kI2cByteUs * bytes); }

int16_t sat16(double v) {
  if (v > 32767.0) return 32767;
  if (v < -32768.0) return -32768;
  return static_cast<int16_t>(std::lrint(v));
}

// Rotate a world vector into the body frame using q (body->world, wxyz).
void world_to_body(const float q[4], const double w[3], double b[3]) {
  double qw = q[0], qx = -q[1], qy = -q[2], qz = -q[3];  // conjugate
  // v' = q v q*
  double tx = 2 * (qy * w[2] - qz * w[1]);
  double ty = 2 * (qz * w[0] - qx * w[2]);
  double tz = 2 * (qx * w[1] - qy * w[0]);
  b[0] = w[0] + qw * tx + (qy * tz - qz * ty);
  b[1] = w[1] + qw * ty + (qz * tx - qx * tz);
  b[2] = w[2] + qw * tz + (qx * ty - qy * tx);
}

// ---------------------------------------------------------------- ICM-20948
struct Icm20948 {
  uint8_t bank = 0;
  uint8_t regs[4][128]{};
  uint64_t last_sample_us = 0;
  double gyro_f[3]{}, acc_f[3]{};   // DLPF states (physical units: dps, g)
  double gyro_rw[3]{}, acc_rw[3]{}; // bias random-walk states (dps, g)
  int16_t acc_out[3]{}, gyro_out[3]{};
  bool initialised = false;

  void reset() {
    std::memset(regs, 0, sizeof(regs));
    bank = 0;
    regs[0][0x00] = 0xEA;  // WHO_AM_I
    regs[0][0x06] = 0x41;  // PWR_MGMT_1: sleep, clk auto
    regs[2][0x01] = 0x01;  // GYRO_CONFIG_1 reset value (FCHOICE=1, FS=250dps, DLPF 0)
    regs[2][0x14] = 0x01;  // ACCEL_CONFIG reset value (FCHOICE=1, FS=2g, DLPF 0)
    initialised = true;
  }
  bool asleep() const { return regs[0][0x06] & 0x40; }
  bool bypass() const { return (regs[0][0x0F] & 0x02) && !(regs[0][0x03] & 0x20); }

  static double gyro_bw(uint8_t cfg) {
    static const double t[8] = {196.6, 151.8, 119.5, 51.2, 23.9, 11.6, 5.7, 361.4};
    return (cfg & 1) ? t[(cfg >> 3) & 7] : 0.0;  // FCHOICE=0 -> DLPF bypassed
  }
  static double acc_bw(uint8_t cfg) {
    static const double t[8] = {246.0, 246.0, 111.4, 50.4, 23.9, 11.5, 5.7, 473.0};
    return (cfg & 1) ? t[(cfg >> 3) & 7] : 0.0;
  }
  double gyro_lsb_per_dps() const { static const double s[4] = {131.0, 65.5, 32.8, 16.4}; return s[(regs[2][0x01] >> 1) & 3]; }
  double acc_lsb_per_g() const { static const double s[4] = {16384.0, 8192.0, 4096.0, 2048.0}; return s[(regs[2][0x14] >> 1) & 3]; }
  double gyro_odr() const { return 1125.0 / (1.0 + regs[2][0x00]); }
  double acc_odr() const { return 1125.0 / (1.0 + ((regs[2][0x10] & 0x0F) << 8 | regs[2][0x11])); }

  void sample() {
    if (asleep() || !sitl_truth.valid) return;
    const double odr = gyro_odr();
    const double T   = 1.0 / odr;
    uint64_t period  = static_cast<uint64_t>(T * 1e6);
    if (period == 0) period = 1;
    uint64_t n = (sitl_time_us - last_sample_us) / period;
    if (n == 0) return;
    if (n > 64) { n = 64; }
    last_sample_us = sitl_time_us - ((sitl_time_us - last_sample_us) % period);

    const double gbw = gyro_bw(regs[2][0x01]), abw = acc_bw(regs[2][0x14]);
    const double ga = gbw > 0 ? T / (1.0 / (2 * kPi * gbw) + T) : 1.0;
    const double aa = abw > 0 ? T / (1.0 / (2 * kPi * abw) + T) : 1.0;
    // Noise density -> per-sample std-dev at the internal sample rate.
    const double gs = sitl_params.gyro_noise_dps * std::sqrt(odr / 2.0);
    const double as = sitl_params.accel_noise_g * std::sqrt(odr / 2.0);
    // Bias random walk (per internal sample): sigma * sqrt(T) per step.
    const double grw = sitl_params.gyro_bias_rw_dps * std::sqrt(T), arw = sitl_params.accel_bias_rw_g * std::sqrt(T);
    for (uint64_t k = 0; k < n; ++k) {
      for (int i = 0; i < 3; ++i) {
        if (grw > 0) gyro_rw[i] += grw * sitl_randn();
        if (arw > 0) acc_rw[i] += arw * sitl_randn();
        double g = sitl_truth.gyro_rad_s[i] * 180.0 / kPi + sitl_params.gyro_bias_dps[i] + gyro_rw[i] + gs * sitl_randn();
        double a = sitl_truth.specific_force[i] / kG + sitl_params.accel_bias_g[i] + acc_rw[i] + as * sitl_randn();
        gyro_f[i] += ga * (g - gyro_f[i]);
        acc_f[i] += aa * (a - acc_f[i]);
      }
    }
    for (int i = 0; i < 3; ++i) {
      gyro_out[i] = sat16(gyro_f[i] * gyro_lsb_per_dps());
      acc_out[i]  = sat16(acc_f[i] * acc_lsb_per_g());
    }
    // Bank 0 data registers, big-endian: ACCEL_XOUT_H at 0x2D, GYRO_XOUT_H at 0x33, TEMP at 0x39.
    for (int i = 0; i < 3; ++i) {
      regs[0][0x2D + 2 * i]     = static_cast<uint8_t>(acc_out[i] >> 8);
      regs[0][0x2D + 2 * i + 1] = static_cast<uint8_t>(acc_out[i] & 0xFF);
      regs[0][0x33 + 2 * i]     = static_cast<uint8_t>(gyro_out[i] >> 8);
      regs[0][0x33 + 2 * i + 1] = static_cast<uint8_t>(gyro_out[i] & 0xFF);
    }
    int16_t t = sat16((sitl_params.baro_temp_c - 21.0) * 333.87);  // datasheet: 333.87 LSB/degC, 21 degC offset
    regs[0][0x39] = static_cast<uint8_t>(t >> 8);
    regs[0][0x3A] = static_cast<uint8_t>(t & 0xFF);
  }

  bool write(uint8_t reg, uint8_t val) {
    if (reg == 0x7F) { bank = (val >> 4) & 3; return true; }
    if (bank == 0 && reg == 0x06 && (val & 0x80)) { reset(); return true; }  // H_RESET
    regs[bank][reg & 0x7F] = val;
    return true;
  }
  bool read(uint8_t reg, uint8_t len, uint8_t *buf) {
    if (bank == 0 && reg >= 0x2D && reg <= 0x3A) sample();
    for (uint8_t i = 0; i < len; ++i) {
      uint8_t r = reg + i;
      buf[i] = (r == 0x7F) ? static_cast<uint8_t>(bank << 4) : regs[bank][r & 0x7F];
    }
    return true;
  }
} icm;

// ---------------------------------------------------------------- AK09916
struct Ak09916 {
  uint8_t mode = 0;
  bool drdy = false;
  uint64_t meas_done_us = 0;
  bool measuring = false;
  int16_t out[3]{};

  void start_single() {
    measuring    = true;
    drdy         = false;
    meas_done_us = sitl_time_us + 7200;  // single measurement time (typ.)
  }
  void update() {
    if (measuring && sitl_time_us >= meas_done_us) {
      measuring = false;
      if (sitl_truth.valid) {
        double bw[3] = {sitl_params.mag_world_ut[0], sitl_params.mag_world_ut[1], sitl_params.mag_world_ut[2]};
        double bb[3];
        world_to_body(sitl_truth.quat_wxyz, bw, bb);
        // AK09916 axes inside the ICM-20948 package: X same, Y and Z inverted
        // relative to the accel/gyro frame. The firmware undoes this with
        // MAG_AK09916_ALIGN = CW180_DEG_FLIP.
        double chip[3] = {bb[0], -bb[1], -bb[2]};
        for (int i = 0; i < 3; ++i) out[i] = sat16((chip[i] + sitl_params.mag_noise_ut * sitl_randn()) / 0.15);  // 0.15 uT/LSB
      }
      drdy = true;
    }
  }
  bool write(uint8_t reg, uint8_t val) {
    if (reg == 0x32 && (val & 1)) { mode = 0; drdy = false; measuring = false; return true; }  // CNTL3 SRST
    if (reg == 0x31) {                                                                        // CNTL2
      mode = val & 0x1F;
      if (mode == 0x01) start_single();
      return true;
    }
    return true;
  }
  bool read(uint8_t reg, uint8_t len, uint8_t *buf) {
    update();
    for (uint8_t i = 0; i < len; ++i) {
      uint8_t r = reg + i;
      uint8_t v = 0;
      switch (r) {
        case 0x00: v = 0x48; break;                   // WIA1
        case 0x01: v = 0x09; break;                   // WIA2
        case 0x10: v = drdy ? 0x01 : 0x00; break;     // ST1
        case 0x11: v = out[0] & 0xFF; break;
        case 0x12: v = (out[0] >> 8) & 0xFF; break;
        case 0x13: v = out[1] & 0xFF; break;
        case 0x14: v = (out[1] >> 8) & 0xFF; break;
        case 0x15: v = out[2] & 0xFF; break;
        case 0x16: v = (out[2] >> 8) & 0xFF; break;
        case 0x18: v = 0x00; drdy = false; break;     // ST2 (read releases data)
        case 0x31: v = mode; break;
        default: v = 0; break;
      }
      buf[i] = v;
    }
    if (reg <= 0x16 && reg + len > 0x11) drdy = false;  // data read
    return true;
  }
} mag;

// ---------------------------------------------------------------- ICP-10111
struct Icp10111 {
  // OTP calibration constants returned to the driver (any self-consistent set works,
  // because the model inverts the driver's own conversion formula exactly).
  const uint16_t otp[4] = {1800, 2600, 2200, 3840};
  enum class Next { None, Id, Otp, Data } next = Next::None;
  int otp_idx = 0;
  uint64_t conv_done_us = 0;
  uint64_t last_conv_us = 0;        // previous conversion start (drift random walk)
  double drift_m = 0.0;             // baro altitude-equivalent drift state
  uint32_t conv_us = 0;
  uint8_t data[9]{};

  static uint8_t crc8(const uint8_t *d, int n) {
    uint8_t c = 0xFF;
    for (int i = 0; i < n; ++i) {
      c ^= d[i];
      for (int b = 0; b < 8; ++b) c = (c & 0x80) ? static_cast<uint8_t>((c << 1) ^ 0x31) : static_cast<uint8_t>(c << 1);
    }
    return c;
  }

  // Inverse of icp10111_calculate() in the firmware driver.
  uint32_t raw_p_for(double p_pa, uint16_t raw_t) const {
    const double pcal[3] = {45000.0, 80000.0, 105000.0};
    const double lut_lower = 3.5 * 1048576.0, lut_upper = 11.5 * 1048576.0;
    const double qf = 1.0 / 16777216.0, of = 2048.0;
    double t  = static_cast<double>(raw_t) - 32768.0;
    double s1 = lut_lower + (otp[0] * t * t) * qf;
    double s2 = of * otp[3] + (otp[1] * t * t) * qf;
    double s3 = lut_upper + (otp[2] * t * t) * qf;
    double den = s3 * (pcal[0] - pcal[1]) + s1 * (pcal[1] - pcal[2]) + s2 * (pcal[2] - pcal[0]);
    double c = (s1 * s2 * (pcal[0] - pcal[1]) + s2 * s3 * (pcal[1] - pcal[2]) + s3 * s1 * (pcal[2] - pcal[0])) / den;
    double a = (pcal[0] * s1 - pcal[1] * s2 - (pcal[1] - pcal[0]) * c) / (s1 - s2);
    double b = (pcal[0] - a) * (s1 + c);
    double raw = b / (p_pa - a) - c;
    if (raw < 0) raw = 0;
    if (raw > 16777215.0) raw = 16777215.0;
    return static_cast<uint32_t>(std::lrint(raw));
  }

  void start(uint32_t us) {
    conv_us      = us;
    conv_done_us = sitl_time_us + us;
    next         = Next::Data;
    // Ground pressure from the ISA at the arena's MSL altitude, then an isothermal (hypsometric)
    // layer at the configured air temperature — the same physics the firmware inverts in
    // icp10111BaroCalculateAltitude() with the sensor's temperature reading.
    double z    = sitl_truth.valid ? sitl_truth.pos_m[2] : 0.0;
    // Slow baro errors (noise profiles): altitude-equivalent random walk + prop-wash bias near the ground
    // that scales with thrust (mean motor duty / 0.45 ~ hover) and decays with height.
    if (last_conv_us != 0 && sitl_params.baro_drift_rw_m > 0) {
      double dt = (sitl_time_us - last_conv_us) * 1e-6;
      drift_m += sitl_params.baro_drift_rw_m * std::sqrt(dt > 0 ? dt : 0) * sitl_randn();
    }
    last_conv_us = sitl_time_us;
    double thrust = 0;
    for (int i = 0; i < sitl_motor_count && i < SITL_MAX_MOTORS; ++i) thrust += static_cast<double>(sitl_motor_duty[i]);
    thrust = sitl_motor_count ? std::min<double>(1.0, thrust / sitl_motor_count / 0.45) : 0.0;
    double hgt = z > 0 ? z : 0.0;
    z += drift_m + sitl_params.baro_ground_bias_m * thrust *
         std::exp(-hgt / (sitl_params.baro_ground_scale_m > 1e-3 ? sitl_params.baro_ground_scale_m : 1e-3));
    double p_gr = 101325.0 * std::pow(1.0 - 2.25577e-5 * sitl_params.baro_ground_msl_m, 5.25588);
    double T_k  = sitl_params.baro_temp_c + 273.15;
    double p    = p_gr * std::exp(-9.80665 * z / (287.053 * T_k)) + sitl_params.baro_noise_pa * sitl_randn();
    uint16_t raw_t = static_cast<uint16_t>(std::lrint((sitl_params.baro_temp_c + 45.0) * 65536.0 / 175.0));
    uint32_t raw_p = raw_p_for(p, raw_t);
    data[0] = raw_t >> 8; data[1] = raw_t & 0xFF; data[2] = crc8(data, 2);
    data[3] = (raw_p >> 16) & 0xFF; data[4] = (raw_p >> 8) & 0xFF; data[5] = crc8(data + 3, 2);
    data[6] = raw_p & 0xFF; data[7] = 0; data[8] = crc8(data + 6, 2);
  }

  bool write_raw(uint8_t len, const uint8_t *d) {
    if (len < 2) return true;
    uint16_t cmd = static_cast<uint16_t>(d[0] << 8 | d[1]);
    switch (cmd) {
      case 0xEFC8: next = Next::Id; break;
      case 0xC595: otp_idx = 0; next = Next::None; break;
      case 0xC7F7: next = Next::Otp; break;
      case 0x609C: start(1800); break;   // LP
      case 0x6825: start(6300); break;   // N
      case 0x70DF: start(23800); break;  // LN
      case 0x7866: start(94500); break;  // ULN
      default: break;
    }
    return true;
  }
  bool read_raw(uint8_t len, uint8_t *buf) {
    std::memset(buf, 0, len);
    switch (next) {
      case Next::Id: { uint8_t id[2] = {0x08, 0x48}; std::memcpy(buf, id, len < 2 ? len : 2); next = Next::None; return true; }
      case Next::Otp: {
        uint16_t v = otp[otp_idx & 3];
        otp_idx++;
        if (len > 0) buf[0] = v >> 8;
        if (len > 1) buf[1] = v & 0xFF;
        next = Next::None;
        return true;
      }
      case Next::Data:
        if (sitl_time_us < conv_done_us) return false;  // conversion running: device NACKs the read
        std::memcpy(buf, data, len < 9 ? len : 9);
        return true;
      default: return false;
    }
  }
} baro;

// ---------------------------------------------------------------- INA219
struct Ina219 {
  uint16_t config = 0x399F;
  static constexpr double kShuntOhm = 0.020;  // PE1206FRE470R02L = 20 mOhm (part number noted in firmware ina219.h)
  uint16_t reg(uint8_t r) const {
    double v = (sitl_truth.valid ? sitl_truth.vbat_v : 4.1) + sitl_params.vbat_noise_v * sitl_randn();
    double i = sitl_truth.valid ? sitl_truth.current_a : 0.05;
    switch (r) {
      case 0x00: return config;
      case 0x01: {  // shunt voltage, LSB 10 uV, two's complement
        long s = std::lrint(i * kShuntOhm / 10e-6);
        if (s > 32767) s = 32767;
        if (s < -32768) s = -32768;
        return static_cast<uint16_t>(static_cast<int16_t>(s));
      }
      case 0x02: {  // bus voltage: bits 15..3 = V / 4 mV, bit1 CNVR
        long b = std::lrint(v / 0.004);
        if (b < 0) b = 0;
        if (b > 8191) b = 8191;
        return static_cast<uint16_t>((b << 3) | 0x02);
      }
      default: return 0;
    }
  }
} ina;

struct DeviceRead { bool ok; };

bool reg_write(uint8_t addr, uint8_t reg, const uint8_t *d, uint8_t len) {
  switch (addr) {
    case 0x68:
      if (sitl_params.fail_imu) return false;
      for (uint8_t i = 0; i < len; ++i) icm.write(reg + i, d[i]);
      return true;
    case 0x0C:
      if (sitl_params.fail_mag || !icm.bypass()) return false;
      for (uint8_t i = 0; i < len; ++i) mag.write(reg + i, d[i]);
      return true;
    case 0x40:
      if (reg == 0x00 && len >= 2) ina.config = static_cast<uint16_t>(d[0] << 8 | d[1]);
      return true;
    default: return false;
  }
}

bool reg_read(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf) {
  switch (addr) {
    case 0x68:
      if (sitl_params.fail_imu) return false;
      return icm.read(reg, len, buf);
    case 0x0C:
      if (sitl_params.fail_mag || !icm.bypass()) return false;
      return mag.read(reg, len, buf);
    case 0x40:
      for (uint8_t i = 0; i < len; i += 2) {
        uint16_t v = ina.reg(static_cast<uint8_t>(reg + i / 2));
        buf[i] = v >> 8;
        if (i + 1 < len) buf[i + 1] = v & 0xFF;
      }
      return true;
    default: return false;
  }
}

}  // namespace

extern "C" {

void i2cInit(I2CDevice index) {
  (void)index;
  if (!icm.initialised) icm.reset();
}

bool i2cWriteBuffer(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *data) {
  bus_time(2 + len);
  bool ok = reg_write(addr, reg, data, len);
  if (!ok) g_i2c_errors++;
  return ok;
}

bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t data) { return i2cWriteBuffer(addr, reg, 1, &data); }

uint8_t i2cRead(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf) {
  bus_time(3 + len);
  bool ok = reg_read(addr, reg, len, buf);
  if (!ok) g_i2c_errors++;
  return ok;
}

bool i2cWriteBufferwithoutregister(uint8_t addr, uint8_t len, uint8_t *data) {
  bus_time(1 + len);
  if (addr == 0x63 && !sitl_params.fail_baro) return baro.write_raw(len, data);
  g_i2c_errors++;
  return false;
}
bool i2cWritewithoutregister(uint8_t addr, uint8_t data) { return i2cWriteBufferwithoutregister(addr, 1, &data); }

uint8_t i2cReadwithoutregister(uint8_t addr, uint8_t len, uint8_t *buf) {
  bus_time(1 + len);
  if (addr == 0x63 && !sitl_params.fail_baro && baro.read_raw(len, buf)) return true;
  g_i2c_errors++;
  return false;
}
uint8_t i2cReadDevice(uint8_t addr, uint8_t len, uint8_t *buf) { return i2cReadwithoutregister(addr, len, buf); }

// 16-bit register variants are only used by the VL53L1X ranging driver (not fitted).
bool i2cWriteBuffer_v2(uint8_t, uint16_t, uint8_t, uint8_t *) { g_i2c_errors++; return false; }
bool i2cWrite_v2(uint8_t, uint16_t, uint8_t) { g_i2c_errors++; return false; }
uint8_t i2cRead_v2(uint8_t, uint16_t, uint8_t, uint8_t *) { g_i2c_errors++; return false; }

uint16_t i2cGetErrorCounter(void) { return g_i2c_errors; }

}  // extern "C"
