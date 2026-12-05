# Flight report — mission 1

Started 2026-12-05T18:36:00, recorded 55.3 s.

| Drone | Type | Pose samples | Setpoint samples | Camera samples | State samples |
| --- | --- | ---: | ---: | ---: | ---: |
| pluto_0 | sim | 15177 | 800 | 0 | 1107 |
| pluto_1 | sim | 15177 | 800 | 0 | 1107 |
| pluto_2 | sim | 15177 | 800 | 0 | 1107 |
| pluto_3 | sim | 15177 | 800 | 0 | 1107 |

## Phases

| Phase | Start (s) | End (s) | Duration (s) |
| --- | ---: | ---: | ---: |
| preflight | 0.0 | 5.6 | 5.6 |
| ready | 5.6 | 13.4 | 7.9 |
| transit | 13.4 | 31.4 | 18.0 |
| wave | 31.4 | 46.4 | 15.0 |
| land | 46.4 | 55.3 | 8.9 |

## Tracking error (commanded setpoint vs achieved pose)

*Same-instant*: pose(t) − setpoint(t). *Lag-compensated*: pose(t) − setpoint(t − lag), with the lag (response delay) per axis that minimises the RMS error, searched over 0–1.5 s. The lag is not estimated on an axis whose setpoint barely moves (std < 5 cm); there both errors are the same. All errors in cm.

| Drone | Axis | Lag (s) | Same-instant RMS | P95 | Max | Lag-comp. RMS | P95 | Max | Bias |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 | X | 0.00 | 1.7 | 3.7 | 6.3 | 1.7 | 3.7 | 6.3 | -0.0 |
| pluto_0 | Y | 0.00 | 1.4 | 2.7 | 6.2 | 1.4 | 2.7 | 6.2 | 0.1 |
| pluto_0 | Z | 0.04 | 4.7 | 8.3 | 9.9 | 4.6 | 7.9 | 9.3 | -2.0 |
| pluto_0 | **XY** | | **2.2** | 5.0 | 7.1 | **2.2** | 5.0 | 7.1 | |
| pluto_0 | **3D** | | **5.2** | 8.7 | 10.6 | **5.1** | 8.4 | 9.4 | |
| pluto_1 | X | 0.00 | 1.5 | 3.3 | 6.2 | 1.5 | 3.3 | 6.2 | 0.0 |
| pluto_1 | Y | 0.00 | 1.9 | 3.9 | 6.6 | 1.9 | 3.9 | 6.6 | 0.0 |
| pluto_1 | Z | 0.04 | 4.9 | 8.4 | 10.0 | 4.9 | 8.0 | 9.3 | -2.4 |
| pluto_1 | **XY** | | **2.4** | 5.3 | 7.1 | **2.4** | 5.3 | 7.1 | |
| pluto_1 | **3D** | | **5.5** | 8.8 | 10.4 | **5.4** | 8.6 | 9.6 | |
| pluto_2 | X | 0.00 | 1.7 | 4.3 | 5.8 | 1.7 | 4.3 | 5.8 | -0.0 |
| pluto_2 | Y | 0.00 | 1.4 | 2.8 | 6.2 | 1.4 | 2.8 | 6.2 | 0.0 |
| pluto_2 | Z | 0.04 | 4.9 | 8.4 | 10.3 | 4.9 | 7.7 | 9.1 | -2.4 |
| pluto_2 | **XY** | | **2.2** | 5.2 | 7.3 | **2.2** | 5.2 | 7.3 | |
| pluto_2 | **3D** | | **5.4** | 9.0 | 11.5 | **5.4** | 8.3 | 10.5 | |
| pluto_3 | X | 0.00 | 1.4 | 2.7 | 5.7 | 1.4 | 2.7 | 5.7 | -0.0 |
| pluto_3 | Y | 0.00 | 1.5 | 3.5 | 5.5 | 1.5 | 3.5 | 5.5 | 0.0 |
| pluto_3 | Z | 0.04 | 4.7 | 7.9 | 10.7 | 4.7 | 7.5 | 9.4 | -2.1 |
| pluto_3 | **XY** | | **2.0** | 4.6 | 6.2 | **2.0** | 4.6 | 6.2 | |
| pluto_3 | **3D** | | **5.1** | 8.3 | 11.9 | **5.1** | 7.8 | 10.7 | |

### 3D RMS error by phase (cm, same-instant / lag-compensated)

| Drone | transit | wave | land |
| --- | ---: | ---: | ---: |
| pluto_0 | 3.6 / 3.6 | 6.3 / 5.9 | 6.1 / 6.4 |
| pluto_1 | 4.0 / 4.1 | 6.5 / 6.2 | 6.1 / 6.5 |
| pluto_2 | 3.8 / 3.9 | 6.8 / 6.5 | 5.6 / 5.9 |
| pluto_3 | 3.8 / 3.8 | 6.3 / 6.0 | 5.5 / 5.9 |

## Noise

Standard deviation about a 0.5 s centred moving mean, in cm. *Ground*: drone not in an airborne state (static on the pad, i.e. sensor noise). *Airborne*: also contains fast motion and vibration. Camera = raw ArUco pose, EKF = filtered pose.

| Drone | Signal | Ground | Airborne |
| --- | --- | ---: | ---: |
| pluto_0 | EKF X | 0.01 | 0.10 |
| pluto_0 | EKF Y | 0.00 | 0.09 |
| pluto_0 | EKF Z | 0.15 | 0.55 |
| pluto_0 | Firmware altitude | 0.54 | 1.03 |
| pluto_1 | EKF X | 0.01 | 0.10 |
| pluto_1 | EKF Y | 0.02 | 0.11 |
| pluto_1 | EKF Z | 0.14 | 0.56 |
| pluto_1 | Firmware altitude | 0.66 | 1.00 |
| pluto_2 | EKF X | 0.01 | 0.09 |
| pluto_2 | EKF Y | 0.01 | 0.09 |
| pluto_2 | EKF Z | 0.14 | 0.57 |
| pluto_2 | Firmware altitude | 0.60 | 0.98 |
| pluto_3 | EKF X | 0.00 | 0.09 |
| pluto_3 | EKF Y | 0.01 | 0.09 |
| pluto_3 | EKF Z | 0.14 | 0.57 |
| pluto_3 | Firmware altitude | 0.53 | 1.01 |

## MSP link

Reply time is the client's baseline (fastest recent) round trip; status age is the time since the last MSP_STATUS reply, sampled at the DroneState rate.

| Drone | Type | RTT mean / p95 / max (ms) | Status age mean / p95 / max (ms) | Lost replies | Skipped polls | Link drops | Link down | State rate (Hz) | Max state gap (s) | Battery (V) |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| pluto_0 | sim | 0.4 / 0.5 / 1.0 | 44 / 81 / 93 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.07 | 4.10 → 3.91 |
| pluto_1 | sim | 0.5 / 0.8 / 1.0 | 45 / 83 / 89 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.07 | 4.10 → 4.10 |
| pluto_2 | sim | 0.4 / 0.6 / 0.7 | 44 / 81 / 90 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.07 | 4.10 → 4.10 |
| pluto_3 | sim | 0.4 / 0.7 / 0.9 | 45 / 83 / 89 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.07 | 4.10 → 4.10 |

## Separation between drones

From the recorded poses at 10 Hz, while both drones report an airborne state. Repel radius 0.50 m, emergency landing below 0.25 m.

| Pair | Min 3D (m) | at (s) | Min horizontal (m) | Mean 3D (m) | 5th pct 3D (m) | Time < repel (s) | Time < critical (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 – pluto_1 | 0.846 | 53.7 | 0.845 | 1.015 | 0.884 | 0.0 | 0.0 |
| pluto_0 – pluto_2 | 1.217 | 53.7 | 1.217 | 1.339 | 1.236 | 0.0 | 0.0 |
| pluto_0 – pluto_3 | 0.721 | 10.5 | 0.713 | 0.857 | 0.728 | 0.0 | 0.0 |
| pluto_1 – pluto_2 | 0.865 | 53.7 | 0.864 | 1.128 | 0.885 | 0.0 | 0.0 |
| pluto_1 – pluto_3 | 1.216 | 53.7 | 1.216 | 1.340 | 1.246 | 0.0 | 0.0 |
| pluto_2 – pluto_3 | 0.671 | 22.2 | 0.671 | 0.862 | 0.723 | 0.0 | 0.0 |

Safety monitor: minimum separation 0.671 m over 1660 messages; 0 freeze, 1 bring-closer and 0 emergency-landing events.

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
