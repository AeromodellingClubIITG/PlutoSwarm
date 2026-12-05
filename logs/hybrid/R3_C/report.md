# Flight report — mission 1

Started 2026-12-05T03:22:04, recorded 62.7 s.

| Drone | Type | Pose samples | Setpoint samples | Camera samples | State samples |
| --- | --- | ---: | ---: | ---: | ---: |
| pluto_0 | real | 3281 | 800 | 0 | 1255 |
| pluto_1 | sim | 2553 | 800 | 2552 | 1222 |
| pluto_2 | sim | 2604 | 800 | 2604 | 1222 |
| pluto_3 | sim | 2555 | 800 | 2553 | 1222 |

## Phases

| Phase | Start (s) | End (s) | Duration (s) |
| --- | ---: | ---: | ---: |
| preflight | 0.0 | 6.7 | 6.7 |
| ready | 6.7 | 21.1 | 14.4 |
| transit | 21.1 | 39.1 | 18.0 |
| wave | 39.1 | 54.1 | 15.0 |
| land | 54.1 | 62.7 | 8.6 |

## Tracking error (commanded setpoint vs achieved pose)

*Same-instant*: pose(t) − setpoint(t). *Lag-compensated*: pose(t) − setpoint(t − lag), with the lag (response delay) per axis that minimises the RMS error, searched over 0–1.5 s. The lag is not estimated on an axis whose setpoint barely moves (std < 5 cm); there both errors are the same. All errors in cm.

| Drone | Axis | Lag (s) | Same-instant RMS | P95 | Max | Lag-comp. RMS | P95 | Max | Bias |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 | X | 0.12 | 3.9 | 7.6 | 11.2 | 3.6 | 7.2 | 9.6 | -0.2 |
| pluto_0 | Y | 0.16 | 3.9 | 8.3 | 12.5 | 3.6 | 7.8 | 9.0 | 1.2 |
| pluto_0 | Z | 0.50 | 9.2 | 19.9 | 40.2 | 5.5 | 11.1 | 28.4 | 2.1 |
| pluto_0 | **XY** | | **5.5** | 10.1 | 13.4 | **5.1** | 9.0 | 10.7 | |
| pluto_0 | **3D** | | **10.7** | 20.7 | 40.6 | **7.5** | 12.0 | 28.9 | |
| pluto_1 | X | 0.00 | 1.4 | 3.3 | 6.2 | 1.4 | 3.3 | 6.2 | 0.1 |
| pluto_1 | Y | 0.00 | 1.3 | 2.4 | 5.8 | 1.3 | 2.4 | 5.8 | 0.0 |
| pluto_1 | Z | 0.00 | 5.3 | 9.6 | 11.0 | 5.3 | 9.6 | 11.0 | -2.8 |
| pluto_1 | **XY** | | **1.9** | 4.4 | 6.2 | **1.9** | 4.4 | 6.2 | |
| pluto_1 | **3D** | | **5.7** | 9.8 | 11.2 | **5.7** | 9.8 | 11.2 | |
| pluto_2 | X | 0.00 | 1.2 | 2.6 | 4.9 | 1.2 | 2.6 | 4.9 | 0.1 |
| pluto_2 | Y | 0.00 | 1.4 | 3.2 | 5.6 | 1.4 | 3.2 | 5.6 | 0.1 |
| pluto_2 | Z | 0.00 | 5.4 | 9.3 | 9.9 | 5.4 | 9.3 | 9.9 | -2.7 |
| pluto_2 | **XY** | | **1.8** | 4.2 | 5.6 | **1.8** | 4.2 | 5.6 | |
| pluto_2 | **3D** | | **5.7** | 9.5 | 11.0 | **5.7** | 9.5 | 11.0 | |
| pluto_3 | X | 0.00 | 1.3 | 3.2 | 5.6 | 1.3 | 3.2 | 5.6 | -0.0 |
| pluto_3 | Y | 0.00 | 1.1 | 2.5 | 4.6 | 1.1 | 2.5 | 4.6 | 0.1 |
| pluto_3 | Z | 0.00 | 5.4 | 9.4 | 10.6 | 5.4 | 9.4 | 10.6 | -2.8 |
| pluto_3 | **XY** | | **1.7** | 4.1 | 5.6 | **1.7** | 4.1 | 5.6 | |
| pluto_3 | **3D** | | **5.6** | 9.6 | 11.6 | **5.6** | 9.6 | 11.6 | |

### 3D RMS error by phase (cm, same-instant / lag-compensated)

| Drone | transit | wave | land |
| --- | ---: | ---: | ---: |
| pluto_0 | 6.1 / 6.2 | 15.5 / 9.1 | 7.3 / 6.9 |
| pluto_1 | 3.9 / 3.9 | 6.3 / 6.3 | 7.7 / 7.7 |
| pluto_2 | 4.0 / 4.0 | 6.7 / 6.7 | 6.9 / 6.9 |
| pluto_3 | 3.8 / 3.8 | 6.9 / 6.9 | 6.6 / 6.6 |

## Noise

Standard deviation about a 0.5 s centred moving mean, in cm. *Ground*: drone not in an airborne state (static on the pad, i.e. sensor noise). *Airborne*: also contains fast motion and vibration. Camera = raw ArUco pose, EKF = filtered pose.

| Drone | Signal | Ground | Airborne |
| --- | --- | ---: | ---: |
| pluto_0 | EKF X | 0.07 | 0.39 |
| pluto_0 | EKF Y | 0.05 | 0.27 |
| pluto_0 | EKF Z | 0.05 | 1.09 |
| pluto_0 | ToF range | 0.11 | 3.50 |
| pluto_0 | Firmware altitude | 0.11 | 1.48 |
| pluto_1 | Camera X | 0.00 | 0.10 |
| pluto_1 | Camera Y | 0.00 | 0.09 |
| pluto_1 | Camera Z | 0.03 | 0.58 |
| pluto_1 | EKF X | 0.00 | 0.10 |
| pluto_1 | EKF Y | 0.00 | 0.09 |
| pluto_1 | EKF Z | 0.03 | 0.58 |
| pluto_1 | Firmware altitude | 0.51 | 1.00 |
| pluto_2 | Camera X | 0.00 | 0.08 |
| pluto_2 | Camera Y | 0.00 | 0.09 |
| pluto_2 | Camera Z | 0.02 | 0.57 |
| pluto_2 | EKF X | 0.00 | 0.08 |
| pluto_2 | EKF Y | 0.00 | 0.09 |
| pluto_2 | EKF Z | 0.02 | 0.57 |
| pluto_2 | Firmware altitude | 0.58 | 0.94 |
| pluto_3 | Camera X | 0.00 | 0.09 |
| pluto_3 | Camera Y | 0.00 | 0.07 |
| pluto_3 | Camera Z | 0.07 | 0.59 |
| pluto_3 | EKF X | 0.00 | 0.09 |
| pluto_3 | EKF Y | 0.00 | 0.07 |
| pluto_3 | EKF Z | 0.07 | 0.59 |
| pluto_3 | Firmware altitude | 0.57 | 0.97 |

## MSP link

Reply time is the client's baseline (fastest recent) round trip; status age is the time since the last MSP_STATUS reply, sampled at the DroneState rate.

| Drone | Type | RTT mean / p95 / max (ms) | Status age mean / p95 / max (ms) | Lost replies | Skipped polls | Link drops | Link down | State rate (Hz) | Max state gap (s) | Battery (V) |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| pluto_0 | real | 41.4 / 42.5 / 42.7 | 63 / 120 / 423 | 0 | 6 | 0 | 0.0 % | 20.0 | 0.06 | 3.88 → 3.78 |
| pluto_1 | sim | 0.2 / 0.3 / 0.4 | 34 / 65 / 69 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.07 | 4.10 → 3.91 |
| pluto_2 | sim | 0.2 / 0.3 / 0.4 | 34 / 65 / 68 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 4.07 |
| pluto_3 | sim | 0.2 / 0.3 / 0.3 | 35 / 66 / 68 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 4.09 |

## Separation between drones

From the recorded poses at 10 Hz, while both drones report an airborne state. Repel radius 0.50 m, emergency landing below 0.25 m.

| Pair | Min 3D (m) | at (s) | Min horizontal (m) | Mean 3D (m) | 5th pct 3D (m) | Time < repel (s) | Time < critical (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 – pluto_1 | 0.816 | 54.5 | 0.810 | 0.934 | 0.868 | 0.0 | 0.0 |
| pluto_0 – pluto_2 | 1.183 | 33.7 | 1.178 | 1.379 | 1.230 | 0.0 | 0.0 |
| pluto_0 – pluto_3 | 0.743 | 13.9 | 0.739 | 0.884 | 0.780 | 0.0 | 0.0 |
| pluto_1 – pluto_2 | 0.850 | 18.6 | 0.849 | 0.894 | 0.854 | 0.0 | 0.0 |
| pluto_1 – pluto_3 | 0.863 | 21.9 | 0.863 | 1.142 | 0.867 | 0.0 | 0.0 |
| pluto_2 – pluto_3 | 0.876 | 54.2 | 0.875 | 0.905 | 0.883 | 0.0 | 0.0 |

Safety monitor: minimum separation 0.742 m over 1881 messages; 1 freeze, 3 bring-closer and 0 emergency-landing events.
Reasons: fused odometry unavailable or stale for [1].

## Files

Raw samples: `pose.csv` (EKF/filtered pose), `camera.csv` (raw ArUco), `setpoint.csv`, `state.csv` (MSP, ToF, baro, flight state), `safety.csv`, `phases.csv`; derived: `errors.csv`, `separation.csv`, `summary.json`.

## Plots

![pluto_0_xyz.png](pluto_0_xyz.png)
![pluto_0_error.png](pluto_0_error.png)
![pluto_1_xyz.png](pluto_1_xyz.png)
![pluto_1_error.png](pluto_1_error.png)
![pluto_2_xyz.png](pluto_2_xyz.png)
![pluto_2_error.png](pluto_2_error.png)
![pluto_3_xyz.png](pluto_3_xyz.png)
![pluto_3_error.png](pluto_3_error.png)
![separation.png](separation.png)
![msp.png](msp.png)
