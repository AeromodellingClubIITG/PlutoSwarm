# State of one Pluto 1.2, published by pluto_rc_interface/drone_manager on /pluto_N/state.
# Identical for a simulated drone (magis_sitl) and a physical drone: everything except `pose`
# comes from Magis V2 over MSP; `pose` is the pose-source input the controller is using.

std_msgs/Header header

uint8 drone_id
string state                 # DISCONNECTED | IDLE | ARMED | TAKEOFF | ACQUIRING | FLYING | LANDING | MANUAL
                             # ACQUIRING: baro take-off done, hovering in alt-hold until the pose source sees the drone

# --- MSP link / firmware status (MSP_STATUS)
bool link_ok                 # MSP telemetry received within the last 0.5 s
bool rc_streaming            # manager has enabled the RC stream
bool armed
bool ok_to_arm
uint16 flight_flags          # Magis V2 flightIndicatorFlag (see docs/msp_interface.md)
uint16 i2c_errors            # rises if a sensor stops answering (firmware has no other sensor-failure flag)

# --- MSP link health (host side, pluto_msp client); NaN / 0 while disconnected
float32 msp_status_age_s     # time since the last MSP_STATUS reply
float32 msp_rtt_ms           # baseline (fastest recent) reply time
uint32 msp_lost_replies      # cumulative for this connection
uint32 msp_polls_skipped     # telemetry cycles withheld by backpressure, cumulative for this connection

# --- firmware estimates (MSP_ATTITUDE, MSP_ALTITUDE, MSP_ANALOG)
float32 roll_deg
float32 pitch_deg
float32 heading_deg
float32 fw_alt_m             # firmware baro/acc altitude estimate, relative to its arming ground level
float32 fw_vario_m_s
float32 vbat_v
float32 current_a
uint8 battery_pct
float32 tof_range_m          # raw slant distance, NaN when unavailable
bool tof_active              # accepted ToF is currently correcting the estimator
float32 baro_alt_m           # pressure-only altitude, NaN when unavailable
bool imu_active              # fresh IMU input for the estimator

# --- what the manager is sending (wire order R, P, T, Y, AUX1..AUX4)
uint16[8] rc_sent

# --- RC profile used by the manager and GCS manual controls
bool legacy_alt_hold
uint16 alt_hold_deadband 40
uint16 rc_mid 1500
uint16 roll_pitch_deadband
uint8 rc_rate 90
uint8 rc_expo 65
float32 max_angle_deg 20.0

# --- pose source and controller
bool pose_valid              # accepted camera tracking within the configured timeout
geometry_msgs/Pose pose      # latest pose-source pose (world frame, ENU)
geometry_msgs/Point target   # current position setpoint (valid in TAKEOFF / FLYING / LANDING)
