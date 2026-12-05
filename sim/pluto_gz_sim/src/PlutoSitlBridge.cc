/*
 * pluto_gz_sim::PlutoSitlBridge — Gazebo Harmonic system plugin that couples one
 * Pluto 1.2 model to one magis_sitl process (real Magis V2 firmware) in lockstep.
 *
 * Each physics step (PreUpdate, priority -10 so it runs before the motor models):
 *   1. read base_link state (pose, velocities, acceleration) -> sensor packet
 *   2. send it to magis_sitl and BLOCK until the reply (firmware advanced by dt)
 *   3. convert the four brushed-motor PWM duties to rotor speed commands
 *        omega = omega_full * duty^exponent * vbat / v_ref   (clamped)
 *      and write them to the model's Actuators component, which the
 *      MulticopterMotorModel systems read in the same step.
 *   4. integrate a simple 1S LiPo model (SoC, sag) from the motor duties.
 *
 * lockstep_mode:
 *   strict    (default) the motor command computed from the state at step k is applied at step k.
 *   pipelined the reply for step k-1 is applied at step k while the SITL computes step k in
 *             parallel with physics and with the other drones' SITLs. Adds one physics step (4 ms)
 *             of actuator latency; used for many-drone runs where strict lockstep's serial
 *             round trips limit the real-time factor. Firmware time == sim time in both modes.
 *
 * Firmware time therefore equals simulation time whatever the real-time factor.
 *
 * Disturbances (noise profiles, doc 04; all default off):
 *   motor_gains   "g0 g1 g2 g3" per FIRMWARE motor: omega_cmd *= g_i (thrust mismatch, hover-throttle spread)
 *   wind_sigma_mps2 / wind_corr_s / wind_z_ratio / wind_seed: Ornstein-Uhlenbeck (low-passed random)
 *                 acceleration per world axis, applied as a force mass * a on the link every step
 * While magis_sitl is not connected the motors are commanded to zero and the
 * plugin retries the connection (non-blocking) every 0.5 s of wall time.
 */
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/actuators.pb.h>
#include <gz/math/Inertial.hh>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/transport/Node.hh>

#include "pluto_sitl_protocol.h"

namespace pluto_gz_sim {

using namespace gz;
using namespace gz::sim;

class PlutoSitlBridge : public System, public ISystemConfigure, public ISystemPreUpdate {
 public:
  ~PlutoSitlBridge() override {
    if (!tof_topic_.empty()) node_.Unsubscribe(tof_topic_);
    Disconnect();
  }

  void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &sdf, EntityComponentManager &ecm,
                 EventManager &) override {
    model_ = Model(entity);
    if (!model_.Valid(ecm)) {
      gzerr << "[PlutoSitlBridge] must be attached to a model\n";
      return;
    }
    name_      = model_.Name(ecm);
    auto get_s = [&](const char *k, const std::string &d) { return sdf->HasElement(k) ? sdf->Get<std::string>(k) : d; };
    auto get_d = [&](const char *k, double d) { return sdf->HasElement(k) ? sdf->Get<double>(k) : d; };
    host_            = get_s("sitl_host", "127.0.0.1");
    port_            = static_cast<int>(get_d("sitl_port", 9100));
    reply_timeout_ms_ = static_cast<int>(get_d("reply_timeout_ms", 5000));
    omega_full_      = get_d("omega_full", 3000.0);
    pwm_exponent_    = get_d("pwm_exponent", 1.0);
    v_ref_           = get_d("v_ref", 4.0);
    max_omega_       = get_d("max_rot_velocity", 3000.0);
    cap_mah_         = get_d("battery_capacity_mah", 600.0);
    v_full_          = get_d("battery_v_full", 4.2);
    v_empty_         = get_d("battery_v_empty", 3.5);
    r_int_           = get_d("battery_r_internal", 0.12);
    i_idle_          = get_d("battery_i_idle", 0.15);
    i_motor_full_    = get_d("battery_i_motor_full", 1.6);
    soc_             = get_d("battery_soc_start", 0.95);
    pipelined_       = get_s("lockstep_mode", "strict") == "pipelined";
    std::istringstream mm(get_s("motor_map", "0 1 2 3"));
    for (int i = 0; i < 4; ++i) mm >> motor_map_[i];
    std::istringstream mg(get_s("motor_gains", "1 1 1 1"));
    for (int i = 0; i < 4; ++i) mg >> motor_gain_[i];
    wind_sigma_ = get_d("wind_sigma_mps2", 0.0);
    wind_tau_   = std::max(0.05, get_d("wind_corr_s", 1.0));
    wind_zr_    = get_d("wind_z_ratio", 0.3);
    wind_rng_.seed(static_cast<uint32_t>(get_d("wind_seed", 1)));

    const std::string link_name = get_s("link_name", "base_link");
    link_ = Link(model_.LinkByName(ecm, link_name));
    if (!link_.Valid(ecm)) {
      gzerr << "[PlutoSitlBridge] link " << link_name << " not found in " << name_ << "\n";
      return;
    }
    link_.EnableVelocityChecks(ecm, true);
    link_.EnableAccelerationChecks(ecm, true);

    tof_topic_ = get_s("firmware_tof_topic", "");
    if (!tof_topic_.empty() && !node_.Subscribe(tof_topic_, &PlutoSitlBridge::OnTof, this)) {
      gzerr << "[PlutoSitlBridge] Failed to subscribe to " << tof_topic_ << "\n";
      return;
    }
    state_pub_ = node_.Advertise<msgs::Float_V>(get_s("state_topic", "/" + name_ + "/sitl/state"));
    actuators_.mutable_velocity()->Resize(4, 0.0);
    configured_ = true;
    gzmsg << "[PlutoSitlBridge] " << name_ << ": magis_sitl at " << host_ << ":" << port_
          << ", omega = " << omega_full_ << " * duty^" << pwm_exponent_ << " * vbat/" << v_ref_
          << ", lockstep " << (pipelined_ ? "pipelined (+1 step actuator latency)" : "strict")
          << ", motor gains " << motor_gain_[0] << " " << motor_gain_[1] << " " << motor_gain_[2] << " " << motor_gain_[3]
          << ", wind sigma " << wind_sigma_ << " m/s^2 (tau " << wind_tau_ << " s)\n";
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (!configured_ || info.paused) return;
    const auto dt_us = std::chrono::duration_cast<std::chrono::microseconds>(info.dt).count();
    if (dt_us <= 0) return;

    if (fd_ < 0) TryConnect();

    double duty[4] = {0, 0, 0, 0};
    uint32_t flags = 0;
    uint64_t fw_time = 0;
    uint16_t value[4] = {0, 0, 0, 0};
    if (fd_ >= 0 && pipelined_ && outstanding_) {
      PlutoSitlMotorPacket m{};
      if (RecvAll(&m, sizeof(m)) && m.magic == PLUTO_SITL_MOTOR_MAGIC && m.seq == seq_) {
        for (int i = 0; i < 4; ++i) { last_duty_[i] = std::clamp<double>(m.motor_duty[i], 0.0, 1.0); last_value_[i] = m.motor_value[i]; }
        last_flags_ = m.flags;
        last_fw_time_ = m.fw_time_us;
      } else {
        gzerr << "[PlutoSitlBridge] " << name_ << ": lost lockstep with magis_sitl (no/invalid reply); motors off\n";
        Disconnect();
      }
      outstanding_ = false;
    }
    if (fd_ >= 0 && pipelined_) {
      PlutoSitlSensorPacket p{};
      p.magic       = PLUTO_SITL_SENSOR_MAGIC;
      p.version     = PLUTO_SITL_PROTOCOL_VERSION;
      p.seq         = ++seq_;
      p.dt_us       = static_cast<uint32_t>(dt_us);
      p.sim_time_us = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(info.simTime).count());
      FillState(ecm, p);
      p.vbat_v    = static_cast<float>(vbat_);
      p.current_a = static_cast<float>(current_);
      if (SendAll(&p, sizeof(p))) outstanding_ = true; else Disconnect();
      for (int i = 0; i < 4; ++i) { duty[i] = last_duty_[i]; value[i] = last_value_[i]; }
      flags   = last_flags_;
      fw_time = last_fw_time_;
    } else if (fd_ >= 0) {
      PlutoSitlSensorPacket p{};
      p.magic       = PLUTO_SITL_SENSOR_MAGIC;
      p.version     = PLUTO_SITL_PROTOCOL_VERSION;
      p.seq         = ++seq_;
      p.dt_us       = static_cast<uint32_t>(dt_us);
      p.sim_time_us = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(info.simTime).count());
      FillState(ecm, p);
      p.vbat_v    = static_cast<float>(vbat_);
      p.current_a = static_cast<float>(current_);
      PlutoSitlMotorPacket m{};
      if (SendAll(&p, sizeof(p)) && RecvAll(&m, sizeof(m)) && m.magic == PLUTO_SITL_MOTOR_MAGIC && m.seq == p.seq) {
        for (int i = 0; i < 4; ++i) { duty[i] = std::clamp<double>(m.motor_duty[i], 0.0, 1.0); value[i] = m.motor_value[i]; }
        flags   = m.flags;
        fw_time = m.fw_time_us;
      } else {
        gzerr << "[PlutoSitlBridge] " << name_ << ": lost lockstep with magis_sitl (no/invalid reply); motors off\n";
        Disconnect();
      }
    }

    // Battery: open-circuit voltage linear in SoC, IR sag from motor + idle current.
    const double dt = dt_us * 1e-6;
    double i_mot = 0;
    for (double d : duty) i_mot += i_motor_full_ * std::pow(d, 1.5);
    current_ = i_idle_ + i_mot;
    soc_     = std::max(0.0, soc_ - current_ * dt / 3.6 / cap_mah_);
    vbat_    = v_empty_ + (v_full_ - v_empty_) * soc_ - current_ * r_int_;

    double omega[4];
    for (int i = 0; i < 4; ++i) {
      omega[i] = std::min(max_omega_, motor_gain_[i] * omega_full_ * std::pow(duty[i], pwm_exponent_) * vbat_ / v_ref_);
      actuators_.mutable_velocity()->Set(motor_map_[i], omega[i]);
    }
    // Wind / gust disturbance: OU process per axis, force = mass * a (world frame)
    if (wind_sigma_ > 0) {
      if (mass_ <= 0) {
        auto in = link_.WorldInertial(ecm);
        mass_ = in ? in->MassMatrix().Mass() : 0.054;
      }
      const double k = std::sqrt(2.0 * dt / wind_tau_);
      for (int a = 0; a < 3; ++a) {
        const double s = wind_sigma_ * (a == 2 ? wind_zr_ : 1.0);
        wind_a_[a] += -wind_a_[a] * dt / wind_tau_ + s * k * wind_n_(wind_rng_);
      }
      link_.AddWorldForce(ecm, math::Vector3d(mass_ * wind_a_[0], mass_ * wind_a_[1], mass_ * wind_a_[2]));
    }
    auto *comp = ecm.Component<components::Actuators>(model_.Entity());
    if (comp) {
      comp->SetData(actuators_, [](const msgs::Actuators &, const msgs::Actuators &) { return false; });
      ecm.SetChanged(model_.Entity(), components::Actuators::typeId, ComponentState::PeriodicChange);
    } else {
      ecm.CreateComponent(model_.Entity(), components::Actuators(actuators_));
    }

    // Debug/state topic: [fw_time_s, flags, value0..3, duty0..3, omega0..3, vbat, current, soc, sim_time_s]
    if (++pub_count_ % 10 == 0) {
      msgs::Float_V s;
      s.add_data(static_cast<float>(fw_time * 1e-6));
      s.add_data(static_cast<float>(flags));
      for (auto v : value) s.add_data(v);
      for (double d : duty) s.add_data(static_cast<float>(d));
      for (double w : omega) s.add_data(static_cast<float>(w));
      s.add_data(static_cast<float>(vbat_));
      s.add_data(static_cast<float>(current_));
      s.add_data(static_cast<float>(soc_));
      s.add_data(static_cast<float>(std::chrono::duration<double>(info.simTime).count()));
      state_pub_.Publish(s);
    }
  }

 private:
  void OnTof(const msgs::LaserScan &msg) {
    if (!msg.has_header() || !msg.header().has_stamp() || msg.ranges_size() != 1) return;
    const auto &stamp = msg.header().stamp();
    const auto time_us = static_cast<uint64_t>(stamp.sec()) * 1000000u + stamp.nsec() / 1000u;
    const auto range = msg.ranges(0);
    std::lock_guard<std::mutex> lock(tof_mutex_);
    tof_stamp_us_ = time_us;
    const auto mm = std::isfinite(range) && range >= msg.range_min() && range < msg.range_max()
                        ? std::lround(range * 1000.0) : 0;
    tof_range_mm_ = mm >= 30 && mm < 2000 ? static_cast<uint16_t>(mm) : 0;
  }

  void FillState(EntityComponentManager &ecm, PlutoSitlSensorPacket &p) {
    auto pose = link_.WorldPose(ecm).value_or(math::Pose3d::Zero);
    auto wv   = link_.WorldAngularVelocity(ecm).value_or(math::Vector3d::Zero);
    auto lv   = link_.WorldLinearVelocity(ecm).value_or(math::Vector3d::Zero);
    auto la   = link_.WorldLinearAcceleration(ecm).value_or(math::Vector3d::Zero);
    const math::Quaterniond &q = pose.Rot();
    const math::Vector3d g(0, 0, -9.80665);
    math::Vector3d w_body = q.RotateVectorReverse(wv);
    math::Vector3d f_body = q.RotateVectorReverse(la - g);
    for (int i = 0; i < 3; ++i) {
      p.gyro_rad_s[i]     = static_cast<float>(w_body[i]);
      p.specific_force[i] = static_cast<float>(f_body[i]);
      p.pos_m[i]          = static_cast<float>(pose.Pos()[i]);
      p.vel_m_s[i]        = static_cast<float>(lv[i]);
    }
    p.quat_wxyz[0] = static_cast<float>(q.W());
    p.quat_wxyz[1] = static_cast<float>(q.X());
    p.quat_wxyz[2] = static_cast<float>(q.Y());
    p.quat_wxyz[3] = static_cast<float>(q.Z());
    std::lock_guard<std::mutex> lock(tof_mutex_);
    if (tof_stamp_us_ <= p.sim_time_us && p.sim_time_us - tof_stamp_us_ <= 150000) {
      p.tof_stamp_us = tof_stamp_us_;
      p.tof_range_mm = tof_range_mm_;
    }
  }

  void TryConnect() {
    auto now = std::chrono::steady_clock::now();
    if (now < next_attempt_) return;
    next_attempt_ = now + std::chrono::milliseconds(500);
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port   = htons(static_cast<uint16_t>(port_));
    inet_pton(AF_INET, host_.c_str(), &a.sin_addr);
    if (connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0) {
      close(fd);
      if (!warned_) { gzmsg << "[PlutoSitlBridge] " << name_ << ": waiting for magis_sitl on port " << port_ << "\n"; warned_ = true; }
      return;
    }
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    fd_     = fd;
    warned_ = false;
    gzmsg << "[PlutoSitlBridge] " << name_ << ": connected to magis_sitl, lockstep running\n";
  }

  void Disconnect() {
    if (fd_ >= 0) close(fd_);
    fd_          = -1;
    outstanding_ = false;
    for (int i = 0; i < 4; ++i) { last_duty_[i] = 0; last_value_[i] = 0; }
  }

  bool SendAll(const void *b, size_t n) {
    auto *c = static_cast<const uint8_t *>(b);
    while (n) {
      ssize_t w = send(fd_, c, n, MSG_NOSIGNAL);
      if (w <= 0) { if (w < 0 && errno == EINTR) continue; return false; }
      c += w; n -= static_cast<size_t>(w);
    }
    return true;
  }

  bool RecvAll(void *b, size_t n) {
    auto *c = static_cast<uint8_t *>(b);
    while (n) {
      pollfd pfd{fd_, POLLIN, 0};
      int r = poll(&pfd, 1, reply_timeout_ms_);
      if (r <= 0) { if (r < 0 && errno == EINTR) continue; return false; }
      ssize_t g = recv(fd_, c, n, 0);
      if (g <= 0) { if (g < 0 && errno == EINTR) continue; return false; }
      c += g; n -= static_cast<size_t>(g);
    }
    return true;
  }

  Model model_{kNullEntity};
  Link link_{kNullEntity};
  std::string name_, host_;
  int port_ = 9100, reply_timeout_ms_ = 5000, fd_ = -1;
  bool configured_ = false, warned_ = false, pipelined_ = false, outstanding_ = false;
  double last_duty_[4] = {0, 0, 0, 0};
  uint16_t last_value_[4] = {0, 0, 0, 0};
  uint32_t last_flags_ = 0;
  uint64_t last_fw_time_ = 0;
  uint32_t seq_ = 0, pub_count_ = 0;
  int motor_map_[4] = {0, 1, 2, 3};
  double motor_gain_[4] = {1, 1, 1, 1};
  double wind_sigma_ = 0, wind_tau_ = 1, wind_zr_ = 0.3, mass_ = 0, wind_a_[3] = {0, 0, 0};
  std::mt19937 wind_rng_{1u};
  std::normal_distribution<double> wind_n_{0.0, 1.0};
  double omega_full_ = 3000, pwm_exponent_ = 1, v_ref_ = 4, max_omega_ = 3000;
  double cap_mah_ = 600, v_full_ = 4.2, v_empty_ = 3.5, r_int_ = 0.12, i_idle_ = 0.15, i_motor_full_ = 1.6;
  double soc_ = 0.95, vbat_ = 4.0, current_ = 0.15;
  std::chrono::steady_clock::time_point next_attempt_{};
  msgs::Actuators actuators_;
  std::string tof_topic_;
  std::mutex tof_mutex_;
  uint64_t tof_stamp_us_ = 0;
  uint16_t tof_range_mm_ = 0;
  transport::Node node_;
  transport::Node::Publisher state_pub_;
};

}  // namespace pluto_gz_sim

GZ_ADD_PLUGIN(pluto_gz_sim::PlutoSitlBridge, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(pluto_gz_sim::PlutoSitlBridge, "pluto_gz_sim::PlutoSitlBridge")
