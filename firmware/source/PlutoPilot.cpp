// Do not remove the include below
#include "PlutoPilot.h"
#include "common/maths.h"
#include "drivers/tof_manager.h"
#include "sensors/barometer.h"

extern "C" int32_t altitudeHoldGetEstimatedAltitude ( void );
extern float _position_base_z;

/**
 * Configures Pluto's receiver mode.
 * AUX channel configurations for ELRS:
 * ARM mode      : Rx_AUX1, range 1300 to 2100 (2-pos switch)
 * ANGLE mode    : Rx_AUX2, range 1300 to 2100 (3-pos switch: mid+high = ANGLE, low = ACRO)
 * MAG mode      : Rx_AUX3, range 1500 to 2100
 * DEV mode      : Rx_AUX4, range 1500 to 2100
 * ALT HOLD / THROTTLE mode : Rx_AUX5, range 1500 to 2100
 *                            (2-pos switch: low = THROTTLE mode, high = ALT HOLD mode)
 */
void plutoRxConfig ( void ) {
  // Receiver mode: Uncomment one line matching your setup.
  Receiver_Mode ( Rx_ESP );    // Onboard ESP
  // Receiver_Mode ( Rx_CAM );    // WiFi CAMERA
  // Receiver_Mode ( Rx_PPM );    // PPM based
  // Receiver_Mode ( Rx_ELRS );      // ExpressLRS (CRSF) on USART1
}

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  XRanging.initAlt ( );    // Downward VL53L0X without an XSHUT wire.
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  // do your one time stuffs here
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  static Interval altitudeLog;
  if ( ! altitudeLog.set ( 200, true ) )
    return;

  const uint16_t rangeMm = tofDownTelemetryMm ( );
  const float roll = Estimate_Get ( Angle, AG_ROLL ) * ( RAD / 10.0f );
  const float pitch = Estimate_Get ( Angle, AG_PITCH ) * ( RAD / 10.0f );
  const float tiltCosine = cos_approx ( roll ) * cos_approx ( pitch );
  if ( rangeMm && tiltCosine > 0.0f )
    Monitor_Print ( "tof_cm=", ( int ) ( rangeMm * tiltCosine / 10.0f ) );
  else
    Monitor_Print ( "tof_cm=NA" );

  Monitor_Print ( " baro_cm=", ( int ) BaroAlt );
  // The inertial prediction uses velocity and bias corrections from the estimator.
  Monitor_Print ( " imu_pred_cm=", ( int ) _position_base_z );
  Monitor_Println ( " fused_cm=", ( int ) altitudeHoldGetEstimatedAltitude ( ) );
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
}
