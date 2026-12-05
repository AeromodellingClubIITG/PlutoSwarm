# Flight report — mission 1

Started 2026-12-04T05:53:14, recorded 59.3 s.

| Drone | Type | Pose samples | Setpoint samples | Camera samples | State samples |
| --- | --- | ---: | ---: | ---: | ---: |
| pluto_0 | real | 3067 | 800 | 0 | 1176 |
| pluto_1 | sim | 2425 | 800 | 2424 | 1168 |
| pluto_2 | sim | 2423 | 800 | 2423 | 1164 |
| pluto_3 | sim | 2444 | 800 | 2449 | 1164 |

## Phases

| Phase | Start (s) | End (s) | Duration (s) |
| --- | ---: | ---: | ---: |
| preflight | 0.0 | 7.2 | 7.2 |
| ready | 7.2 | 16.7 | 9.5 |
| transit | 16.7 | 34.7 | 18.0 |
| wave | 34.7 | 49.7 | 15.0 |
| land | 49.7 | 59.3 | 9.6 |

## Tracking error (commanded setpoint vs achieved pose)

*Same-instant*: pose(t) − setpoint(t). *Lag-compensated*: pose(t) − setpoint(t − lag), with the lag (response delay) per axis that minimises the RMS error, searched over 0–1.5 s. The lag is not estimated on an axis whose setpoint barely moves (std < 5 cm); there both errors are the same. All errors in cm.

| Drone | Axis | Lag (s) | Same-instant RMS | P95 | Max | Lag-comp. RMS | P95 | Max | Bias |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 | X | 0.20 | 7.8 | 13.2 | 20.2 | 7.6 | 12.9 | 16.7 | -5.3 |
| pluto_0 | Y | 0.02 | 4.1 | 9.5 | 12.4 | 4.1 | 9.5 | 12.5 | 0.0 |
| pluto_0 | Z | 0.78 | 13.1 | 29.7 | 36.5 | 7.1 | 15.7 | 21.7 | 1.0 |
| pluto_0 | **XY** | | **8.8** | 15.2 | 20.7 | **8.6** | 14.3 | 17.0 | |
| pluto_0 | **3D** | | **15.7** | 31.6 | 37.0 | **11.2** | 18.6 | 22.2 | |
| pluto_1 | X | 0.00 | 1.1 | 2.1 | 4.7 | 1.1 | 2.1 | 4.7 | -0.0 |
| pluto_1 | Y | 0.00 | 1.3 | 2.8 | 4.7 | 1.3 | 2.8 | 4.7 | -0.0 |
| pluto_1 | Z | 0.00 | 5.5 | 9.9 | 11.1 | 5.5 | 9.9 | 11.1 | -2.9 |
| pluto_1 | **XY** | | **1.7** | 3.8 | 5.2 | **1.7** | 3.8 | 5.2 | |
| pluto_1 | **3D** | | **5.8** | 10.0 | 12.1 | **5.8** | 10.0 | 12.1 | |
| pluto_2 | X | 0.00 | 1.3 | 3.0 | 5.0 | 1.3 | 3.0 | 5.0 | -0.1 |
| pluto_2 | Y | 0.00 | 1.1 | 2.6 | 4.7 | 1.1 | 2.6 | 4.7 | 0.1 |
| pluto_2 | Z | 0.00 | 5.4 | 9.2 | 11.9 | 5.4 | 9.2 | 11.9 | -3.0 |
| pluto_2 | **XY** | | **1.7** | 4.0 | 5.6 | **1.7** | 4.0 | 5.6 | |
| pluto_2 | **3D** | | **5.7** | 9.4 | 12.2 | **5.7** | 9.4 | 12.2 | |
| pluto_3 | X | 0.00 | 1.2 | 2.6 | 5.0 | 1.2 | 2.6 | 5.0 | 0.0 |
| pluto_3 | Y | 0.00 | 1.3 | 3.0 | 5.2 | 1.3 | 3.0 | 5.2 | 0.0 |
| pluto_3 | Z | 0.00 | 5.4 | 9.4 | 10.2 | 5.4 | 9.4 | 10.2 | -2.8 |
| pluto_3 | **XY** | | **1.8** | 4.1 | 5.5 | **1.8** | 4.1 | 5.5 | |
| pluto_3 | **3D** | | **5.7** | 9.6 | 10.6 | **5.7** | 9.6 | 10.6 | |

### 3D RMS error by phase (cm, same-instant / lag-compensated)

| Drone | transit | wave | land |
| --- | ---: | ---: | ---: |
| pluto_0 | 8.5 / 8.7 | 23.0 / 12.8 | 9.7 / 13.2 |
| pluto_1 | 3.9 / 3.9 | 6.9 / 6.9 | 6.8 / 6.8 |
| pluto_2 | 4.1 / 4.1 | 6.8 / 6.8 | 6.5 / 6.5 |
| pluto_3 | 4.0 / 4.0 | 6.6 / 6.6 | 6.9 / 6.9 |

## Noise

Standard deviation about a 0.5 s centred moving mean, in cm. *Ground*: drone not in an airborne state (static on the pad, i.e. sensor noise). *Airborne*: also contains fast motion and vibration. Camera = raw ArUco pose, EKF = filtered pose.

| Drone | Signal | Ground | Airborne |
| --- | --- | ---: | ---: |
| pluto_0 | EKF X | 0.15 | 0.23 |
| pluto_0 | EKF Y | 0.13 | 0.23 |
| pluto_0 | EKF Z | 0.10 | 0.51 |
| pluto_0 | ToF range | 0.18 | 1.12 |
| pluto_0 | Firmware altitude | 0.15 | 0.52 |
| pluto_1 | Camera X | 0.00 | 0.07 |
| pluto_1 | Camera Y | 0.00 | 0.08 |
| pluto_1 | Camera Z | 0.07 | 0.61 |
| pluto_1 | EKF X | 0.00 | 0.07 |
| pluto_1 | EKF Y | 0.00 | 0.08 |
| pluto_1 | EKF Z | 0.07 | 0.61 |
| pluto_1 | Firmware altitude | 0.49 | 0.99 |
| pluto_2 | Camera X | 0.00 | 0.08 |
| pluto_2 | Camera Y | 0.00 | 0.07 |
| pluto_2 | Camera Z | 0.04 | 0.59 |
| pluto_2 | EKF X | 0.00 | 0.08 |
| pluto_2 | EKF Y | 0.00 | 0.07 |
| pluto_2 | EKF Z | 0.04 | 0.59 |
| pluto_2 | Firmware altitude | 0.50 | 0.99 |
| pluto_3 | Camera X | 0.00 | 0.07 |
| pluto_3 | Camera Y | 0.00 | 0.08 |
| pluto_3 | Camera Z | 0.02 | 0.55 |
| pluto_3 | EKF X | 0.00 | 0.07 |
| pluto_3 | EKF Y | 0.00 | 0.08 |
| pluto_3 | EKF Z | 0.02 | 0.55 |
| pluto_3 | Firmware altitude | 0.39 | 0.94 |

## MSP link

Reply time is the client's baseline (fastest recent) round trip; status age is the time since the last MSP_STATUS reply, sampled at the DroneState rate.

| Drone | Type | RTT mean / p95 / max (ms) | Status age mean / p95 / max (ms) | Lost replies | Skipped polls | Link drops | Link down | State rate (Hz) | Max state gap (s) | Battery (V) |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| pluto_0 | real | 40.8 / 42.0 / 42.1 | 61 / 117 / 337 | 0 | 4 | 0 | 0.0 % | 19.8 | 0.37 | 3.87 → 3.77 |
| pluto_1 | sim | 0.2 / 0.3 / 0.3 | 34 / 64 / 116 | 0 | 1 | 0 | 0.0 % | 20.0 | 0.06 | 4.00 → 4.10 |
| pluto_2 | sim | 0.2 / 0.3 / 0.4 | 35 / 65 / 341 | 0 | 1 | 0 | 0.0 % | 19.9 | 0.34 | 4.00 → 4.10 |
| pluto_3 | sim | 0.2 / 0.3 / 0.4 | 34 / 65 / 345 | 0 | 1 | 0 | 0.0 % | 19.9 | 0.34 | 4.00 → 4.00 |

## Separation between drones

From the recorded poses at 10 Hz, while both drones report an airborne state. Repel radius 0.50 m, emergency landing below 0.25 m.

| Pair | Min 3D (m) | at (s) | Min horizontal (m) | Mean 3D (m) | 5th pct 3D (m) | Time < repel (s) | Time < critical (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 – pluto_1 | 0.761 | 21.4 | 0.752 | 0.874 | 0.775 | 0.0 | 0.0 |
| pluto_0 – pluto_2 | 1.210 | 50.5 | 1.193 | 1.288 | 1.226 | 0.0 | 0.0 |
| pluto_0 – pluto_3 | 0.789 | 50.2 | 0.783 | 0.935 | 0.843 | 0.0 | 0.0 |
| pluto_1 – pluto_2 | 0.715 | 14.9 | 0.712 | 0.847 | 0.717 | 0.0 | 0.0 |
| pluto_1 – pluto_3 | 1.233 | 49.8 | 1.233 | 1.320 | 1.257 | 0.0 | 0.0 |
| pluto_2 – pluto_3 | 0.876 | 49.7 | 0.875 | 1.062 | 0.889 | 0.0 | 0.0 |

Safety monitor: minimum separation 0.715 m over 1761 messages; 2 freeze, 0 bring-closer and 0 emergency-landing events.
Reasons: fused odometry unavailable or stale for [0, 1, 2, 3]; fused odometry unavailable or stale for [0]; fused odometry unavailable or stale for [1, 2, 3]; fused odometry unavailable or stale for [3].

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
