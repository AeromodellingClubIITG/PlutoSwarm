# Flight report — mission 1

Started 2026-12-05T03:13:22, recorded 57.3 s.

| Drone | Type | Pose samples | Setpoint samples | Camera samples | State samples |
| --- | --- | ---: | ---: | ---: | ---: |
| pluto_0 | real | 2907 | 800 | 0 | 1146 |
| pluto_1 | sim | 2381 | 800 | 2381 | 1090 |
| pluto_2 | sim | 2382 | 800 | 2382 | 1090 |
| pluto_3 | sim | 2382 | 800 | 2382 | 1090 |

## Phases

| Phase | Start (s) | End (s) | Duration (s) |
| --- | ---: | ---: | ---: |
| preflight | 0.0 | 7.2 | 7.2 |
| ready | 7.2 | 16.4 | 9.2 |
| transit | 16.4 | 34.4 | 18.0 |
| wave | 34.4 | 49.4 | 15.0 |
| land | 49.4 | 57.3 | 8.0 |

## Tracking error (commanded setpoint vs achieved pose)

*Same-instant*: pose(t) − setpoint(t). *Lag-compensated*: pose(t) − setpoint(t − lag), with the lag (response delay) per axis that minimises the RMS error, searched over 0–1.5 s. The lag is not estimated on an axis whose setpoint barely moves (std < 5 cm); there both errors are the same. All errors in cm.

| Drone | Axis | Lag (s) | Same-instant RMS | P95 | Max | Lag-comp. RMS | P95 | Max | Bias |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 | X | 0.30 | 5.9 | 16.4 | 21.5 | 5.4 | 14.4 | 19.2 | -2.2 |
| pluto_0 | Y | 0.00 | 4.4 | 8.9 | 11.2 | 4.4 | 8.9 | 11.2 | 1.8 |
| pluto_0 | Z | 0.44 | 10.0 | 23.8 | 35.0 | 7.3 | 14.0 | 28.4 | -0.6 |
| pluto_0 | **XY** | | **7.4** | 17.8 | 22.6 | **7.0** | 16.1 | 21.5 | |
| pluto_0 | **3D** | | **12.4** | 24.1 | 35.1 | **10.2** | 18.7 | 28.5 | |
| pluto_1 | X | 0.02 | 0.5 | 1.0 | 1.3 | 0.5 | 1.0 | 1.3 | -0.1 |
| pluto_1 | Y | 0.00 | 0.7 | 1.3 | 1.9 | 0.7 | 1.3 | 1.9 | -0.0 |
| pluto_1 | Z | 0.00 | 4.8 | 8.3 | 10.6 | 4.8 | 8.3 | 10.6 | -1.9 |
| pluto_1 | **XY** | | **0.9** | 1.6 | 2.3 | **0.9** | 1.6 | 2.2 | |
| pluto_1 | **3D** | | **4.9** | 8.3 | 10.6 | **4.9** | 8.3 | 10.6 | |
| pluto_2 | X | 0.02 | 0.4 | 0.9 | 1.2 | 0.4 | 0.8 | 1.3 | 0.0 |
| pluto_2 | Y | 0.00 | 0.6 | 1.0 | 1.1 | 0.6 | 1.0 | 1.1 | 0.0 |
| pluto_2 | Z | 0.00 | 5.1 | 9.0 | 9.8 | 5.1 | 9.0 | 9.8 | -2.4 |
| pluto_2 | **XY** | | **0.7** | 1.2 | 1.6 | **0.7** | 1.2 | 1.6 | |
| pluto_2 | **3D** | | **5.1** | 9.1 | 9.8 | **5.1** | 9.1 | 9.8 | |
| pluto_3 | X | 0.00 | 0.6 | 1.3 | 1.7 | 0.6 | 1.3 | 1.7 | -0.1 |
| pluto_3 | Y | 0.00 | 0.7 | 1.4 | 2.0 | 0.7 | 1.4 | 2.0 | 0.1 |
| pluto_3 | Z | 0.00 | 5.4 | 9.1 | 11.7 | 5.4 | 9.1 | 11.7 | -2.6 |
| pluto_3 | **XY** | | **0.9** | 1.9 | 2.6 | **0.9** | 1.9 | 2.6 | |
| pluto_3 | **3D** | | **5.5** | 9.1 | 11.7 | **5.5** | 9.1 | 11.7 | |

### 3D RMS error by phase (cm, same-instant / lag-compensated)

| Drone | transit | wave | land |
| --- | ---: | ---: | ---: |
| pluto_0 | 10.8 / 10.2 | 15.9 / 11.2 | 6.4 / 7.5 |
| pluto_1 | 4.0 / 4.0 | 5.5 / 5.5 | 5.5 / 5.5 |
| pluto_2 | 3.8 / 3.8 | 5.6 / 5.6 | 6.8 / 6.8 |
| pluto_3 | 4.3 / 4.3 | 6.5 / 6.5 | 6.1 / 6.1 |

## Noise

Standard deviation about a 0.5 s centred moving mean, in cm. *Ground*: drone not in an airborne state (static on the pad, i.e. sensor noise). *Airborne*: also contains fast motion and vibration. Camera = raw ArUco pose, EKF = filtered pose.

| Drone | Signal | Ground | Airborne |
| --- | --- | ---: | ---: |
| pluto_0 | EKF X | 0.08 | 0.37 |
| pluto_0 | EKF Y | 0.08 | 0.28 |
| pluto_0 | EKF Z | 0.05 | 1.26 |
| pluto_0 | ToF range | 0.12 | 3.30 |
| pluto_0 | Firmware altitude | 0.00 | 1.54 |
| pluto_1 | Camera X | 0.00 | 0.02 |
| pluto_1 | Camera Y | 0.00 | 0.03 |
| pluto_1 | Camera Z | 0.04 | 0.58 |
| pluto_1 | EKF X | 0.00 | 0.02 |
| pluto_1 | EKF Y | 0.00 | 0.03 |
| pluto_1 | EKF Z | 0.04 | 0.58 |
| pluto_1 | Firmware altitude | 0.49 | 0.97 |
| pluto_2 | Camera X | 0.01 | 0.04 |
| pluto_2 | Camera Y | 0.00 | 0.02 |
| pluto_2 | Camera Z | 0.09 | 0.56 |
| pluto_2 | EKF X | 0.01 | 0.04 |
| pluto_2 | EKF Y | 0.00 | 0.02 |
| pluto_2 | EKF Z | 0.09 | 0.56 |
| pluto_2 | Firmware altitude | 0.84 | 0.95 |
| pluto_3 | Camera X | 0.00 | 0.03 |
| pluto_3 | Camera Y | 0.00 | 0.04 |
| pluto_3 | Camera Z | 0.05 | 0.59 |
| pluto_3 | EKF X | 0.00 | 0.03 |
| pluto_3 | EKF Y | 0.00 | 0.04 |
| pluto_3 | EKF Z | 0.05 | 0.59 |
| pluto_3 | Firmware altitude | 0.53 | 0.99 |

## MSP link

Reply time is the client's baseline (fastest recent) round trip; status age is the time since the last MSP_STATUS reply, sampled at the DroneState rate.

| Drone | Type | RTT mean / p95 / max (ms) | Status age mean / p95 / max (ms) | Lost replies | Skipped polls | Link drops | Link down | State rate (Hz) | Max state gap (s) | Battery (V) |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| pluto_0 | real | 40.7 / 42.6 / 43.2 | 68 / 143 / 481 | 0 | 37 | 0 | 0.0 % | 20.0 | 0.15 | 4.18 → 4.08 |
| pluto_1 | sim | 0.2 / 0.2 / 0.3 | 34 / 64 / 68 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 3.91 |
| pluto_2 | sim | 0.2 / 0.3 / 0.4 | 34 / 65 / 69 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 3.91 |
| pluto_3 | sim | 0.2 / 0.2 / 0.3 | 35 / 65 / 73 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 3.92 |

## Separation between drones

From the recorded poses at 10 Hz, while both drones report an airborne state. Repel radius 0.50 m, emergency landing below 0.25 m.

| Pair | Min 3D (m) | at (s) | Min horizontal (m) | Mean 3D (m) | 5th pct 3D (m) | Time < repel (s) | Time < critical (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 – pluto_1 | 0.576 | 18.0 | 0.552 | 0.705 | 0.629 | 0.0 | 0.0 |
| pluto_0 – pluto_2 | 0.747 | 19.5 | 0.745 | 1.604 | 0.823 | 0.0 | 0.0 |
| pluto_0 – pluto_3 | 0.684 | 23.5 | 0.683 | 1.170 | 0.764 | 0.0 | 0.0 |
| pluto_1 – pluto_2 | 0.914 | 9.6 | 0.914 | 1.186 | 0.926 | 0.0 | 0.0 |
| pluto_1 – pluto_3 | 0.646 | 48.6 | 0.603 | 0.925 | 0.653 | 0.0 | 0.0 |
| pluto_2 – pluto_3 | 0.644 | 40.8 | 0.635 | 0.727 | 0.653 | 0.0 | 0.0 |

Safety monitor: minimum separation 0.575 m over 1702 messages; 1 freeze, 1 bring-closer and 0 emergency-landing events.
Reasons: fused odometry unavailable or stale for [0, 1, 2, 3]; fused odometry unavailable or stale for [1, 2, 3]; fused odometry unavailable or stale for [1].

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
