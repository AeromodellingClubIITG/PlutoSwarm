# One Drone Planner flight stabilization

The local planner implements a 60 cm takeoff by sending RC throttle through MSP. Its default 20 cm/s request reaches the local firmware as a **3 cm/s stick-rate request**. Correct the planner-to-firmware conversion first. For X/Y, verify the attitude mode and camera yaw reference before changing gains.

The planner, MSP client, and GCS changes are implemented in this workspace. The firmware behavior below was used as the reference. The flashed firmware, active settings, marker mounting, and flight response still need verification.

## Build and configuration

Rebuild through `pluto_rc_interface` and source the rebuilt workspace on both the manager and GCS machines because `DroneState` now carries the active RC profile.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to pluto_rc_interface
source install/local_setup.bash
```

The manager reads rate and expo through `MSP_RC_TUNING` and stick center through `MSP_RX_CONFIG` on connection. If the board differs from the source defaults, set `rc_profile.alt_hold_deadband`, `rc_profile.roll_pitch_deadband`, and `rc_profile.max_angle_deg` in the manager’s parameters. The GCS uses the profile carried in manager state for manual inputs. The older throttle mapping defaults on with ROS simulation time and can be selected explicitly with `rc_profile.legacy_alt_hold` for an older build running on wall time. The takeoff height is still 60 cm by default in the GCS.

The near-pad landing threshold is `land_detect_z` (default 0.06 m). Tracked landing uses height relative to the takeoff pad and fused vertical speed. Fallback landing uses fresh onboard altitude and variometer data. A fresh valid MSP range reading prevents disarming if it exceeds the larger of the near-pad threshold and the arming-pad range plus 1 cm. This accounts for a sensor mounted above the feet.

## Altitude and takeoff

1. **Match the planner’s throttle conversion to normal firmware altitude hold.** The planner currently uses 400 stick counts per m/s. The firmware subtracts a configurable deadband and scales the remaining travel to 40 cm/s up and 30 cm/s down, using integer arithmetic. Make the planner use the active deadband and the firmware’s rate limits. For an integer rate magnitude in cm/s, compute `offset = deadband + ceil(rate * (500 - deadband) / max_rate)`. Use `1500 + offset` for climb, `1500 - offset` for descent, and `1500` for zero. Clamp the rate before converting. Recheck the manual override limits and both takeoff modes. [Planner conversion and limits](src/pluto_rc_interface/pluto_rc_interface/rc.py#L68) · [Firmware stick mapping](../onedrone/src/main/flight/altitudehold.cpp#L606)

   | Intended rate | Current throttle | Current firmware request | Proposed throttle |
   | --- | ---: | ---: | ---: |
   | 15 cm/s climb | 1560 | 1 cm/s climb | 1713 |
   | 20 cm/s climb | 1580 | 3 cm/s climb | 1770 |
   | 22 cm/s climb | 1588 | 4 cm/s climb | 1793 |
   | 22 cm/s descent | 1412 | 3 cm/s descent | 1122 |

   These values assume the default deadband of 40 counts. They describe stick-rate requests before the onboard altitude and velocity controllers act. [Firmware defaults](../onedrone/src/main/config/config.cpp#L364)

2. **Use the corrected conversion for minimum altitude corrections.** The current fallback sends `1500 ± 44` when altitude error exceeds the tolerance, but integer scaling makes both inputs request zero movement. At the default deadband, `1552` requests 1 cm/s up and `1444` requests 1 cm/s down. Use the shared conversion for that minimum correction and retain the configured altitude-error tolerance. [Planner vertical controller](src/pluto_rc_interface/pluto_rc_interface/controller.py#L107)

3. **Confirm proximity to the pad before disarming on touchdown.** Require a fresh near-pad height and sustained low vertical speed. Use camera or range height when available and check both the pose and baro landing paths. The firmware applies a 5 cm/s variometer deadband, so a slow descent can look stationary before contact. [Pose landing](src/pluto_rc_interface/pluto_rc_interface/drone_manager.py#L752) · [Baro landing](src/pluto_rc_interface/pluto_rc_interface/drone_manager.py#L474) · [Firmware variometer](../onedrone/src/main/flight/altitudehold.cpp#L1057)

### Firmware behavior to account for

- The **50 cm target leash** pauses advancement when the internal target gets too far ahead of estimated altitude. The controller slews the rate from the start. A native firmware altitude goal has a separate 60 cm/s climb cap and starts braking within 22.5 cm of the goal when cruising at that cap. Keep the planner’s 60 cm target for the first verification of the throttle change. [Firmware setpoint shaping](../onedrone/src/main/flight/altitudehold.cpp#L799)
- If a firmware maximum altitude is configured, upward stick input is neutralized 25 cm below it. A 60 cm maximum would cut upward stick input at an estimated 35 cm. The limit defaults to disabled and acts on throttle input, so a native goal can continue independently. [Firmware ceiling](../onedrone/src/main/flight/altitudehold.cpp#L1581) · [Throttle cutoff](../onedrone/src/main/mw.cpp#L385)
- If using native takeoff, verify the altitude reference and confirm that a goal was installed. With laser fusion, the goal is absolute above the floor. Without it, the command adds height to the current estimate. The already-armed path can finish handling the command without setting a goal if the throttle is off center. [Native takeoff handling](../onedrone/src/main/command/command.cpp#L117)

## X/Y position hold

1. **Verify ANGLE mode, HEADFREE, and camera yaw.** The planner already rotates world-frame corrections into the drone’s body frame. Keep ANGLE active and HEADFREE inactive so the firmware treats the inputs as body-frame tilt commands. The default ESP/CAM mapping selects MAG at `AUX1=1100`. Measure the marker’s rotation relative to the nose and set `marker_yaw` accordingly. The hardware config currently sets it to zero. [Planner body-frame transform](src/pluto_rc_interface/pluto_rc_interface/controller.py#L99) · [Firmware AUX mapping](../onedrone/src/main/API-Src/RxConfig.cpp#L117) · [Firmware HEADFREE transform](../onedrone/src/main/mw.cpp#L423) · [Camera config](src/pluto_aruco/config/ceiling_runcam5_hardware.yaml#L8)
2. **Use the active roll/pitch settings.** The planner’s lookup matches the firmware defaults for rate 90 and expo 65. The inverse mapping assumes a stick center of 1500, zero roll/pitch deadband, and a 20° firmware inclination limit. Read rate and expo via `MSP_RC_TUNING`, check the remaining settings against the active board profile, and account for any deadband in the inverse mapping. [Planner lookup](src/pluto_rc_interface/pluto_rc_interface/rc.py#L74) · [Firmware stick processing](../onedrone/src/main/mw.cpp#L340) · [MSP tuning response](../onedrone/src/main/io/serial_msp.cpp#L1043)
3. **Base X/Y tracking freshness on accepted camera fixes.** The pose callback updates freshness before the EKF decides whether to accept a fix. Record the last accepted correction so rejected frames cannot keep X/Y hold marked healthy. When the EKF re-locks after consecutive outliers and resets velocity, clear the horizontal integral as well. Apply the freshness check wherever the manager consumes pose, including the separate fusion worker path. [Pose callback](src/pluto_rc_interface/pluto_rc_interface/pose_source.py#L283) · [EKF rejection and re-lock](src/pluto_rc_interface/pluto_rc_interface/ekf.py#L215) · [Fusion validity](src/pluto_rc_interface/pluto_rc_interface/fusion_process.py#L109)
4. **Cap total tilt and handle integral buildup.** The hardware planner’s 8° cap is applied separately to roll and pitch, which permits about 11° total tilt on a diagonal correction. Limit the horizontal acceleration vector to the requested tilt envelope before converting to sticks. Limit integral buildup while the output is saturated and allow the integral to unwind. [Horizontal controller](src/pluto_rc_interface/pluto_rc_interface/controller.py#L88) · [Hardware gains](src/pluto_rc_interface/config/altitude_hardware.yaml#L14)
5. **Check when X/Y hold starts during baro takeoff.** This path keeps roll and pitch centered until estimated altitude exceeds 12 cm, `takeoff_xy_hold` is enabled, and pose is valid. If the run used baro takeoff, check these conditions in the log before interpreting early drift as an X/Y gain problem. [Baro takeoff X/Y gate](src/pluto_rc_interface/pluto_rc_interface/drone_manager.py#L515)

## Verification

- Check center, minimum nonzero commands, and both rate limits against the firmware math. With props off, verify that the outgoing RC stream requests 20 cm/s with throttle 1770 under the default settings.
- With props off, replay the same world +X position error at two headings, with the drone stationary and the target held fixed. With the nose along world +X, expect pitch above 1500 and roll near center. With the nose along world +Y, expect roll above 1500 and pitch near center. Compare reported camera yaw, active flight modes, and outgoing RC together.
- Replay rejected camera frames and an EKF re-lock. Check that X/Y tracking freshness follows accepted fixes and the horizontal integral clears on re-lock. Check that a diagonal correction respects the total tilt limit.
- In the first controlled flight after the bench checks, log requested and measured altitude, outgoing RC, camera and fused X/Y, estimated yaw, and the planner state. Verify that the drone approaches the 60 cm target, holds X/Y, and disarms after touchdown.
