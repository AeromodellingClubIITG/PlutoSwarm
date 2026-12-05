# Flight report — mission 2

Started 2026-12-05T18:38:59, recorded 53.6 s.

| Drone | Type | Pose samples | Setpoint samples | Camera samples | State samples |
| --- | --- | ---: | ---: | ---: | ---: |
| pluto_0 | sim | 14715 | 800 | 0 | 1072 |
| pluto_1 | sim | 14714 | 800 | 0 | 1072 |
| pluto_2 | sim | 14714 | 800 | 0 | 1072 |
| pluto_3 | sim | 14716 | 800 | 0 | 1072 |

## Phases

| Phase | Start (s) | End (s) | Duration (s) |
| --- | ---: | ---: | ---: |
| preflight | 0.0 | 5.0 | 5.0 |
| ready | 5.0 | 12.6 | 7.6 |
| transit | 12.6 | 30.6 | 18.0 |
| wave | 30.6 | 45.6 | 15.0 |
| land | 45.6 | 53.6 | 8.0 |

## Tracking error (commanded setpoint vs achieved pose)

*Same-instant*: pose(t) − setpoint(t). *Lag-compensated*: pose(t) − setpoint(t − lag), with the lag (response delay) per axis that minimises the RMS error, searched over 0–1.5 s. The lag is not estimated on an axis whose setpoint barely moves (std < 5 cm); there both errors are the same. All errors in cm.

| Drone | Axis | Lag (s) | Same-instant RMS | P95 | Max | Lag-comp. RMS | P95 | Max | Bias |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 | X | 0.00 | 1.8 | 4.1 | 5.8 | 1.8 | 4.1 | 5.8 | -0.0 |
| pluto_0 | Y | 0.00 | 1.4 | 3.0 | 6.2 | 1.4 | 3.0 | 6.2 | 0.0 |
| pluto_0 | Z | 0.04 | 5.2 | 8.8 | 11.7 | 5.1 | 8.4 | 10.5 | -2.8 |
| pluto_0 | **XY** | | **2.3** | 5.1 | 7.2 | **2.3** | 5.1 | 7.2 | |
| pluto_0 | **3D** | | **5.7** | 9.3 | 12.6 | **5.6** | 8.9 | 11.5 | |
| pluto_1 | X | 0.00 | 1.5 | 2.7 | 6.1 | 1.5 | 2.7 | 6.1 | -0.0 |
| pluto_1 | Y | 0.00 | 1.7 | 3.1 | 6.0 | 1.7 | 3.1 | 6.0 | 0.0 |
| pluto_1 | Z | 0.04 | 4.8 | 8.0 | 11.0 | 4.8 | 7.8 | 9.4 | -2.5 |
| pluto_1 | **XY** | | **2.2** | 4.8 | 6.3 | **2.2** | 4.8 | 6.3 | |
| pluto_1 | **3D** | | **5.3** | 8.5 | 12.4 | **5.3** | 8.2 | 11.1 | |
| pluto_2 | X | 0.00 | 1.6 | 3.0 | 6.5 | 1.6 | 3.0 | 6.5 | -0.0 |
| pluto_2 | Y | 0.00 | 1.7 | 4.5 | 6.6 | 1.7 | 4.5 | 6.6 | 0.0 |
| pluto_2 | Z | 0.04 | 4.9 | 8.2 | 10.4 | 4.8 | 7.9 | 9.1 | -2.5 |
| pluto_2 | **XY** | | **2.4** | 5.6 | 8.0 | **2.4** | 5.6 | 8.0 | |
| pluto_2 | **3D** | | **5.4** | 8.6 | 11.6 | **5.4** | 8.3 | 10.6 | |
| pluto_3 | X | 0.00 | 1.7 | 3.9 | 6.8 | 1.7 | 3.9 | 6.8 | -0.1 |
| pluto_3 | Y | 0.00 | 1.5 | 2.9 | 6.5 | 1.5 | 2.9 | 6.5 | -0.0 |
| pluto_3 | Z | 0.04 | 5.3 | 8.7 | 11.3 | 5.3 | 8.2 | 10.0 | -2.8 |
| pluto_3 | **XY** | | **2.2** | 5.1 | 7.3 | **2.2** | 5.1 | 7.3 | |
| pluto_3 | **3D** | | **5.8** | 9.2 | 11.7 | **5.8** | 8.7 | 10.4 | |

### 3D RMS error by phase (cm, same-instant / lag-compensated)

| Drone | transit | wave | land |
| --- | ---: | ---: | ---: |
| pluto_0 | 4.0 / 4.0 | 6.9 / 6.7 | 6.3 / 6.7 |
| pluto_1 | 4.0 / 4.0 | 6.4 / 6.2 | 5.7 / 6.1 |
| pluto_2 | 3.8 / 3.8 | 6.6 / 6.4 | 6.0 / 6.3 |
| pluto_3 | 4.1 / 4.1 | 7.1 / 6.8 | 6.4 / 6.8 |

## Noise

Standard deviation about a 0.5 s centred moving mean, in cm. *Ground*: drone not in an airborne state (static on the pad, i.e. sensor noise). *Airborne*: also contains fast motion and vibration. Camera = raw ArUco pose, EKF = filtered pose.

| Drone | Signal | Ground | Airborne |
| --- | --- | ---: | ---: |
| pluto_0 | EKF X | 0.01 | 0.12 |
| pluto_0 | EKF Y | 0.01 | 0.09 |
| pluto_0 | EKF Z | 0.14 | 0.60 |
| pluto_0 | Firmware altitude | 0.51 | 1.01 |
| pluto_1 | EKF X | 0.01 | 0.10 |
| pluto_1 | EKF Y | 0.02 | 0.10 |
| pluto_1 | EKF Z | 0.14 | 0.60 |
| pluto_1 | Firmware altitude | 0.78 | 1.06 |
| pluto_2 | EKF X | 0.00 | 0.09 |
| pluto_2 | EKF Y | 0.01 | 0.10 |
| pluto_2 | EKF Z | 0.16 | 0.60 |
| pluto_2 | Firmware altitude | 0.58 | 1.01 |
| pluto_3 | EKF X | 0.01 | 0.10 |
| pluto_3 | EKF Y | 0.01 | 0.09 |
| pluto_3 | EKF Z | 0.16 | 0.61 |
| pluto_3 | Firmware altitude | 0.75 | 1.04 |

## MSP link

Reply time is the client's baseline (fastest recent) round trip; status age is the time since the last MSP_STATUS reply, sampled at the DroneState rate.

| Drone | Type | RTT mean / p95 / max (ms) | Status age mean / p95 / max (ms) | Lost replies | Skipped polls | Link drops | Link down | State rate (Hz) | Max state gap (s) | Battery (V) |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| pluto_0 | sim | 0.4 / 0.5 / 0.8 | 44 / 84 / 94 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.16 | 4.10 → 3.92 |
| pluto_1 | sim | 0.4 / 0.7 / 0.9 | 44 / 84 / 93 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.16 | 4.10 → 3.98 |
| pluto_2 | sim | 0.3 / 0.6 / 0.6 | 44 / 84 / 93 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.16 | 4.10 → 3.92 |
| pluto_3 | sim | 0.4 / 0.5 / 1.0 | 44 / 84 / 94 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.16 | 4.10 → 3.90 |

## Separation between drones

From the recorded poses at 10 Hz, while both drones report an airborne state. Repel radius 0.50 m, emergency landing below 0.25 m.

| Pair | Min 3D (m) | at (s) | Min horizontal (m) | Mean 3D (m) | 5th pct 3D (m) | Time < repel (s) | Time < critical (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 – pluto_1 | 0.862 | 52.9 | 0.862 | 1.002 | 0.887 | 0.0 | 0.0 |
| pluto_0 – pluto_2 | 0.844 | 52.9 | 0.844 | 0.914 | 0.882 | 0.0 | 0.0 |
| pluto_0 – pluto_3 | 1.202 | 52.9 | 1.201 | 1.390 | 1.248 | 0.0 | 0.0 |
| pluto_1 – pluto_2 | 1.081 | 7.4 | 1.080 | 1.224 | 1.089 | 0.0 | 0.0 |
| pluto_1 – pluto_3 | 0.779 | 17.4 | 0.778 | 0.875 | 0.788 | 0.0 | 0.0 |
| pluto_2 – pluto_3 | 0.850 | 22.5 | 0.850 | 0.923 | 0.865 | 0.0 | 0.0 |

Safety monitor: minimum separation 0.779 m over 1608 messages; 0 freeze, 1 bring-closer and 0 emergency-landing events.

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
