/*
 * magis_sitl: host entry point for the Magis V2 firmware SITL.
 *
 * Runs the firmware's own init() and loop() (compiled from the pinned
 * firmware sources) against the simulated hardware in platform/src, and steps
 * it in lockstep with Gazebo:
 *
 *   for every physics step (dt):
 *     receive vehicle state  -> sensor models (I2C devices) see it
 *     advance firmware time by dt in ticks of --tick-us, calling loop() each tick
 *     reply with the four motor outputs (pwmWriteMotor values / duty)
 *
 * The firmware's control loop is gated by masterConfig.looptime (3500 us) on
 * micros(), exactly as on the MCU. With the default tick of 125 us the
 * control loop runs with its true 3.5 ms period while physics runs at 4 ms.
 *
 * --standalone runs without Gazebo (vehicle at rest on the ground, wall-clock
 * paced) for MSP / boot / arming tests.
 */
#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

extern "C" {
#include "platform.h"
#include "config/runtime_config.h"
#include "flight/failsafe.h"
#include "io/rc_controls.h"
}

// Firmware globals read for the optional debug log (defined in flight/altitudehold.cpp, flight/imu.cpp).
extern int32_t AltHold, setVelocity, errorVelocityI, altHoldThrottleAdjustment, VelocityZ;
extern uint8_t velocityControl;
extern "C" int32_t altitudeHoldGetEstimatedAltitude(void);
extern "C" { extern float BaroAlt; }

#include "pluto_sitl_protocol.h"
#include "sitl_hal.h"

void init(void);             // firmware main.cpp (C++ linkage)
extern "C" void loop(void);  // firmware mw.cpp (declared extern "C" in main.cpp)

namespace {

struct Options {
  int instance       = 0;
  uint16_t msp_port  = 5760;
  uint16_t sim_port  = 9002;
  std::string eeprom = "";
  std::string params = "";
  uint32_t tick_us   = 125;
  bool standalone    = false;
  double tumble_for  = 0.0;  // standalone: tumble the vehicle for this many firmware seconds (mag calibration)
  double speed       = 1.0;  // standalone: pacing relative to wall clock (0 = as fast as possible)
  double debug_period = 0.0; // log firmware alt-hold internals every N firmware seconds while armed
  std::string fault_file = ""; // test hook: words "imu" "baro" "mag" in this file make those devices stop responding
};

// Test hook (NOT firmware behaviour): poll a text file for sensor faults to inject at runtime.
// The listed devices stop ACKing on the simulated I2C bus, exactly as a disconnected chip would.
void poll_fault_file(const std::string &path) {
  static uint64_t next_check = 0;
  static std::string last;
  if (path.empty() || sitl_time_us < next_check) return;
  next_check = sitl_time_us + 100000;  // every 100 ms of firmware time
  std::string content;
  if (FILE *f = std::fopen(path.c_str(), "r")) {
    char buf[256];
    size_t n = std::fread(buf, 1, sizeof(buf) - 1, f);
    std::fclose(f);
    content.assign(buf, n);
  }
  if (content == last) return;
  last = content;
  sitl_params.fail_imu  = content.find("imu") != std::string::npos;
  sitl_params.fail_baro = content.find("baro") != std::string::npos;
  sitl_params.fail_mag  = content.find("mag") != std::string::npos;
  sitl_log("fault injection at %.3f s: imu=%d baro=%d mag=%d", sitl_time_us / 1e6, sitl_params.fail_imu,
           sitl_params.fail_baro, sitl_params.fail_mag);
}

void usage() {
  std::fprintf(stderr,
               "magis_sitl - Magis V2 firmware (PRIMUS_V5) software-in-the-loop\n"
               "  --instance N      drone index (log prefix, UID, RNG seed)       [0]\n"
               "  --msp-port P      TCP port of the emulated ESP/MSP link          [5760]\n"
               "  --sim-port P      TCP port for the Gazebo lockstep connection    [9002]\n"
               "  --eeprom FILE     persistent config flash image                  [/tmp/magis_sitl_<N>.eeprom]\n"
               "  --params FILE     sensor model parameters (key: value)\n"
               "  --tick-us US      firmware time resolution per loop() call       [125]\n"
               "  --standalone      no Gazebo: vehicle at rest, wall-clock paced\n"
               "  --tumble-for S    standalone: rotate the vehicle through all orientations for S firmware seconds\n"
               "  --speed X         standalone: run X times faster than real time (0 = unpaced)       [1]\n"
               "  --debug-period S  log alt-hold internals every S firmware seconds while armed\n"
               "  --fault-file F    TEST HOOK: devices named in F (imu, baro, mag) stop responding on I2C\n");
}

bool read_full(int fd, void *buf, size_t n) {
  auto *p = static_cast<uint8_t *>(buf);
  while (n) {
    ssize_t r = recv(fd, p, n, 0);
    if (r <= 0) {
      if (r < 0 && errno == EINTR) continue;
      return false;
    }
    p += r;
    n -= static_cast<size_t>(r);
  }
  return true;
}
bool write_full(int fd, const void *buf, size_t n) {
  auto *p = static_cast<const uint8_t *>(buf);
  while (n) {
    ssize_t w = send(fd, p, n, MSG_NOSIGNAL);
    if (w <= 0) {
      if (w < 0 && errno == EINTR) continue;
      return false;
    }
    p += w;
    n -= static_cast<size_t>(w);
  }
  return true;
}

int listen_tcp(uint16_t port) {
  int fd  = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in a{};
  a.sin_family      = AF_INET;
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  a.sin_port        = htons(port);
  if (bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0 || listen(fd, 1) != 0) {
    sitl_log("cannot listen on sim port %u: %s", port, std::strerror(errno));
    std::exit(2);
  }
  return fd;
}

void apply_packet(const PlutoSitlSensorPacket &p) {
  sitl_truth.valid       = true;
  sitl_truth.sim_time_us = p.sim_time_us;
  std::memcpy(sitl_truth.gyro_rad_s, p.gyro_rad_s, sizeof(p.gyro_rad_s));
  std::memcpy(sitl_truth.specific_force, p.specific_force, sizeof(p.specific_force));
  std::memcpy(sitl_truth.quat_wxyz, p.quat_wxyz, sizeof(p.quat_wxyz));
  std::memcpy(sitl_truth.pos_m, p.pos_m, sizeof(p.pos_m));
  std::memcpy(sitl_truth.vel_m_s, p.vel_m_s, sizeof(p.vel_m_s));
  sitl_truth.vbat_v    = p.vbat_v;
  sitl_truth.current_a = p.current_a;
  sitl_truth.tof_stamp_us = p.tof_stamp_us;
  sitl_truth.tof_range_mm = p.tof_range_mm;
}

void rest_state() {
  PlutoSitlSensorPacket p{};
  p.specific_force[2] = 9.80665f;
  p.quat_wxyz[0]      = 1.0f;
  p.vbat_v            = 4.0f;
  p.current_a         = 0.05f;
  apply_packet(p);
}

// Standalone helper: orientation sweeping all directions (used for the firmware's
// own 30 s compass calibration). Gravity follows the orientation.
void tumble_state(double t) {
  double a = 0.9 * t, b = 0.53 * t, c = 0.31 * t;
  // q = qz(a) * qy(b) * qx(c)
  double cz = std::cos(a / 2), sz = std::sin(a / 2), cy = std::cos(b / 2), sy = std::sin(b / 2), cx = std::cos(c / 2), sx = std::sin(c / 2);
  float q[4] = {static_cast<float>(cz * cy * cx + sz * sy * sx), static_cast<float>(cz * cy * sx - sz * sy * cx),
                static_cast<float>(cz * sy * cx + sz * cy * sx), static_cast<float>(sz * cy * cx - cz * sy * sx)};
  std::memcpy(sitl_truth.quat_wxyz, q, sizeof(q));
  // specific force = R^T * (0,0,g): third row of R
  double w = q[0], x = q[1], y = q[2], z = q[3];
  sitl_truth.specific_force[0] = static_cast<float>(9.80665 * 2 * (x * z - w * y));
  sitl_truth.specific_force[1] = static_cast<float>(9.80665 * 2 * (y * z + w * x));
  sitl_truth.specific_force[2] = static_cast<float>(9.80665 * (1 - 2 * (x * x + y * y)));
}

// Absolute firmware-time target. Firmware code advances the clock itself inside loop()
// (I2C bus time, busy-waits), so a step can overshoot its target by up to one transaction;
// keeping an absolute target absorbs that overshoot in the next step instead of letting it
// accumulate, so firmware time never drifts from simulation time.
uint64_t g_fw_target_us = 0;

void step_firmware(uint32_t dt_us, uint32_t tick_us) {
  if (g_fw_target_us == 0) g_fw_target_us = sitl_time_us;
  g_fw_target_us += dt_us;
  const uint64_t target = g_fw_target_us;
  static bool rx_up = false;
  while (sitl_time_us < target) {
    uint64_t remaining = target - sitl_time_us;
    sitl_time_us += (remaining < tick_us) ? remaining : tick_us;
    sitl_serial_poll();
    loop();
    bool up = failsafeIsReceivingRxData();
    if (up != rx_up) {
      sitl_log("RX link %s (firmware failsafe view)%s", up ? "UP" : "DOWN", ARMING_FLAG(ARMED) ? " while ARMED" : "");
      rx_up = up;
    }
  }
}

PlutoSitlMotorPacket motor_packet(uint32_t seq) {
  PlutoSitlMotorPacket m{};
  m.magic      = PLUTO_SITL_MOTOR_MAGIC;
  m.version    = PLUTO_SITL_PROTOCOL_VERSION;
  m.seq        = seq;
  m.fw_time_us = sitl_time_us;
  if (ARMING_FLAG(ARMED)) m.flags |= PLUTO_SITL_FLAG_ARMED;
  if (FLIGHT_MODE(ANGLE_MODE)) m.flags |= PLUTO_SITL_FLAG_ANGLE;
  if (FLIGHT_MODE(BARO_MODE)) m.flags |= PLUTO_SITL_FLAG_BARO;
  if (FLIGHT_MODE(FAILSAFE_MODE)) m.flags |= PLUTO_SITL_FLAG_FAILSAFE;
  if (failsafeIsReceivingRxData()) m.flags |= PLUTO_SITL_FLAG_RX_LINK;
  for (int i = 0; i < PLUTO_SITL_MAX_MOTORS; ++i) {
    m.motor_value[i] = sitl_motor_value[i];
    m.motor_duty[i]  = sitl_motor_duty[i];
  }
  return m;
}

}  // namespace

int main(int argc, char **argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> const char * {
      if (i + 1 >= argc) { usage(); std::exit(1); }
      return argv[++i];
    };
    if (a == "--instance") o.instance = std::atoi(next());
    else if (a == "--msp-port") o.msp_port = static_cast<uint16_t>(std::atoi(next()));
    else if (a == "--sim-port") o.sim_port = static_cast<uint16_t>(std::atoi(next()));
    else if (a == "--eeprom") o.eeprom = next();
    else if (a == "--params") o.params = next();
    else if (a == "--tick-us") o.tick_us = static_cast<uint32_t>(std::atoi(next()));
    else if (a == "--standalone") o.standalone = true;
    else if (a == "--tumble-for") o.tumble_for = std::atof(next());
    else if (a == "--speed") o.speed = std::atof(next());
    else if (a == "--debug-period") o.debug_period = std::atof(next());
    else if (a == "--fault-file") o.fault_file = next();
    else if (a == "-h" || a == "--help") { usage(); return 0; }
    else if (a.rfind("--ros-args", 0) == 0) break;  // tolerate being launched as a ROS node
    else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); usage(); return 1; }
  }
  if (o.tick_us == 0) o.tick_us = 125;
  if (o.eeprom.empty()) o.eeprom = "/tmp/magis_sitl_" + std::to_string(o.instance) + ".eeprom";
  sitl_instance = o.instance;
  std::signal(SIGPIPE, SIG_IGN);
  setvbuf(stderr, nullptr, _IOLBF, 0);

  sitl_log("Magis V2 SITL, firmware commit %s, target PRIMUS_V5", MAGIS_FW_COMMIT);
  sitl_params.rng_seed = 1000u + static_cast<uint32_t>(o.instance);
  if (!sitl_params_load(o.params.c_str())) return 1;
  if (!sitl_flash_init(o.eeprom.c_str(), static_cast<uint32_t>(o.instance))) return 1;
  if (!sitl_serial_tcp_init(o.msp_port)) return 1;

  int sim_fd = -1;
  PlutoSitlSensorPacket pkt{};
  if (o.standalone) {
    rest_state();
    sitl_log("standalone mode: vehicle at rest, firmware paced by wall clock");
  } else {
    int lfd = listen_tcp(o.sim_port);
    sitl_log("waiting for Gazebo bridge on 127.0.0.1:%u ...", o.sim_port);
    sim_fd = accept(lfd, nullptr, nullptr);
    close(lfd);
    int one = 1;
    setsockopt(sim_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    if (!read_full(sim_fd, &pkt, sizeof(pkt)) || pkt.magic != PLUTO_SITL_SENSOR_MAGIC ||
        pkt.version != PLUTO_SITL_PROTOCOL_VERSION) {
      sitl_log("bad first packet from Gazebo bridge (protocol mismatch?)");
      return 2;
    }
    apply_packet(pkt);
    sitl_log("Gazebo bridge connected (sim time %.3f s, dt %u us)", pkt.sim_time_us / 1e6, pkt.dt_us);
  }

  // Firmware boot: the real init() (EEPROM, sensor detection, calibration setup,
  // MSP, RX, mixer, PWM). Its delay() calls advance virtual time only; the
  // simulated vehicle is held at its first received state meanwhile.
  init();
  sitl_log("firmware init() complete at firmware time %.3f s", sitl_time_us / 1e6);

  if (o.standalone) {
    const uint32_t dt = 4000;
    const uint64_t t0 = sitl_time_us;
    auto next = std::chrono::steady_clock::now();
    bool tumbling = o.tumble_for > 0;
    if (tumbling) sitl_log("tumbling vehicle for %.1f s (compass calibration)", o.tumble_for);
    for (;;) {
      double t = (sitl_time_us - t0) / 1e6;
      if (tumbling) {
        if (t < o.tumble_for) tumble_state(t);
        else { rest_state(); tumbling = false; sitl_log("tumble finished, vehicle at rest"); }
      }
      step_firmware(dt, o.tick_us);
      static uint64_t next_report = 0;
      if (sitl_time_us >= next_report) {
        if (next_report) sitl_log("standalone progress");
        next_report = sitl_time_us + 10000000ULL;
      }
      if (o.speed > 0) {
        next += std::chrono::microseconds(static_cast<int64_t>(dt / o.speed));
        std::this_thread::sleep_until(next);
      }
    }
  }

  uint64_t next_debug = 0;
  for (;;) {
    step_firmware(pkt.dt_us, o.tick_us);
    poll_fault_file(o.fault_file);
    if (o.debug_period > 0 && ARMING_FLAG(ARMED) && sitl_time_us >= next_debug) {
      next_debug = sitl_time_us + static_cast<uint64_t>(o.debug_period * 1e6);
      sitl_log("dbg truth_z=%.3f BaroAlt=%.1f EstAlt=%d AltHold=%d VelZ=%d velCtl=%u setVel=%d adj=%d errVelI/8192=%d thrCmd=%d motors=%u,%u,%u,%u",
               sitl_truth.pos_m[2], BaroAlt, altitudeHoldGetEstimatedAltitude(), AltHold, VelocityZ, velocityControl, setVelocity,
               altHoldThrottleAdjustment, errorVelocityI / 8192, rcCommand[THROTTLE], sitl_motor_value[0], sitl_motor_value[1],
               sitl_motor_value[2], sitl_motor_value[3]);
    }
    PlutoSitlMotorPacket m = motor_packet(pkt.seq);
    if (!write_full(sim_fd, &m, sizeof(m))) break;
    if (!read_full(sim_fd, &pkt, sizeof(pkt)) || pkt.magic != PLUTO_SITL_SENSOR_MAGIC) break;
    apply_packet(pkt);
  }
  sitl_log("Gazebo bridge disconnected; exiting");
  return 0;
}
