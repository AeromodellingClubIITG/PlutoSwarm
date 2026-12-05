# Flight report — mission 5

Started 2026-12-05T03:26:45, recorded 57.3 s.

| Drone | Type | Pose samples | Setpoint samples | Camera samples | State samples |
| --- | --- | ---: | ---: | ---: | ---: |
| pluto_0 | real | 2968 | 591 | 0 | 1146 |
| pluto_1 | sim | 2388 | 591 | 2388 | 1146 |
| pluto_2 | sim | 2387 | 591 | 2387 | 1146 |
| pluto_3 | sim | 2387 | 591 | 2387 | 1146 |

## Phases

| Phase | Start (s) | End (s) | Duration (s) |
| --- | ---: | ---: | ---: |
| preflight | 0.0 | 4.5 | 4.5 |
| ready | 4.5 | 24.2 | 19.8 |
| transit | 24.2 | 42.2 | 18.0 |
| wave | 42.2 | 53.7 | 11.5 |
| land | 53.7 | 57.3 | 3.6 |

## Tracking error (commanded setpoint vs achieved pose)

*Same-instant*: pose(t) − setpoint(t). *Lag-compensated*: pose(t) − setpoint(t − lag), with the lag (response delay) per axis that minimises the RMS error, searched over 0–1.5 s. The lag is not estimated on an axis whose setpoint barely moves (std < 5 cm); there both errors are the same. All errors in cm.

| Drone | Axis | Lag (s) | Same-instant RMS | P95 | Max | Lag-comp. RMS | P95 | Max | Bias |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 | X | n/a (static) | 4.6 | 9.1 | 12.9 | 4.6 | 9.1 | 12.9 | -3.4 |
| pluto_0 | Y | 0.00 | 5.1 | 11.3 | 13.7 | 5.1 | 11.3 | 13.7 | 3.4 |
| pluto_0 | Z | 0.54 | 10.2 | 21.4 | 25.4 | 5.5 | 10.5 | 13.9 | -1.8 |
| pluto_0 | **XY** | | **6.9** | 14.6 | 16.8 | **6.9** | 14.6 | 16.8 | |
| pluto_0 | **3D** | | **12.4** | 21.8 | 26.1 | **8.8** | 15.6 | 17.3 | |
| pluto_1 | X | 0.10 | 0.4 | 0.8 | 1.1 | 0.4 | 0.8 | 0.9 | -0.1 |
| pluto_1 | Y | 0.00 | 0.8 | 1.5 | 2.5 | 0.8 | 1.5 | 2.5 | 0.0 |
| pluto_1 | Z | 0.00 | 6.5 | 10.6 | 11.8 | 6.5 | 10.6 | 11.8 | -4.6 |
| pluto_1 | **XY** | | **0.9** | 1.6 | 2.6 | **0.9** | 1.7 | 2.6 | |
| pluto_1 | **3D** | | **6.5** | 10.6 | 11.8 | **6.5** | 10.6 | 11.8 | |
| pluto_2 | X | 0.00 | 0.5 | 1.0 | 1.5 | 0.5 | 1.0 | 1.5 | 0.0 |
| pluto_2 | Y | 0.02 | 0.6 | 1.0 | 1.1 | 0.6 | 1.0 | 1.1 | 0.0 |
| pluto_2 | Z | 0.00 | 5.3 | 9.0 | 9.9 | 5.3 | 9.0 | 9.9 | -3.8 |
| pluto_2 | **XY** | | **0.8** | 1.3 | 1.8 | **0.8** | 1.3 | 1.8 | |
| pluto_2 | **3D** | | **5.4** | 9.0 | 9.9 | **5.4** | 9.0 | 9.9 | |
| pluto_3 | X | 0.04 | 0.5 | 0.8 | 0.8 | 0.5 | 0.8 | 0.9 | 0.0 |
| pluto_3 | Y | 0.02 | 0.6 | 1.2 | 1.5 | 0.6 | 1.2 | 1.7 | 0.1 |
| pluto_3 | Z | 0.00 | 5.8 | 9.4 | 10.1 | 5.8 | 9.4 | 10.1 | -4.2 |
| pluto_3 | **XY** | | **0.8** | 1.4 | 1.7 | **0.8** | 1.4 | 1.9 | |
| pluto_3 | **3D** | | **5.8** | 9.4 | 10.2 | **5.8** | 9.4 | 10.2 | |

### 3D RMS error by phase (cm, same-instant / lag-compensated)

| Drone | transit | wave |
| --- | ---: | ---: |
| pluto_0 | 9.9 / 10.0 | 15.5 / 6.7 |
| pluto_1 | 5.3 / 5.3 | 8.1 / 8.1 |
| pluto_2 | 5.0 / 5.0 | 5.9 / 5.9 |
| pluto_3 | 5.3 / 5.3 | 6.6 / 6.6 |

## Noise

Standard deviation about a 0.5 s centred moving mean, in cm. *Ground*: drone not in an airborne state (static on the pad, i.e. sensor noise). *Airborne*: also contains fast motion and vibration. Camera = raw ArUco pose, EKF = filtered pose.

| Drone | Signal | Ground | Airborne |
| --- | --- | ---: | ---: |
| pluto_0 | EKF X | 0.19 | 0.12 |
| pluto_0 | EKF Y | 0.04 | 0.12 |
| pluto_0 | EKF Z | 0.26 | 1.14 |
| pluto_0 | ToF range | 0.29 | 4.20 |
| pluto_0 | Firmware altitude | 0.16 | 1.48 |
| pluto_1 | Camera X | 0.00 | 0.01 |
| pluto_1 | Camera Y | 0.00 | 0.04 |
| pluto_1 | Camera Z | 0.03 | 0.73 |
| pluto_1 | EKF X | 0.00 | 0.01 |
| pluto_1 | EKF Y | 0.00 | 0.04 |
| pluto_1 | EKF Z | 0.03 | 0.73 |
| pluto_1 | Firmware altitude | 0.99 | 1.10 |
| pluto_2 | Camera X | 0.00 | 0.02 |
| pluto_2 | Camera Y | 0.01 | 0.03 |
| pluto_2 | Camera Z | 0.50 | 0.67 |
| pluto_2 | EKF X | 0.00 | 0.02 |
| pluto_2 | EKF Y | 0.01 | 0.03 |
| pluto_2 | EKF Z | 0.50 | 0.67 |
| pluto_2 | Firmware altitude | 0.65 | 0.98 |
| pluto_3 | Camera X | 0.00 | 0.02 |
| pluto_3 | Camera Y | 0.00 | 0.03 |
| pluto_3 | Camera Z | 0.04 | 0.68 |
| pluto_3 | EKF X | 0.00 | 0.02 |
| pluto_3 | EKF Y | 0.00 | 0.03 |
| pluto_3 | EKF Z | 0.04 | 0.68 |
| pluto_3 | Firmware altitude | 0.54 | 1.02 |

## MSP link

Reply time is the client's baseline (fastest recent) round trip; status age is the time since the last MSP_STATUS reply, sampled at the DroneState rate.

| Drone | Type | RTT mean / p95 / max (ms) | Status age mean / p95 / max (ms) | Lost replies | Skipped polls | Link drops | Link down | State rate (Hz) | Max state gap (s) | Battery (V) |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| pluto_0 | real | 9.8 / 42.0 / 42.3 | 77 / 137 / 1037 | 1829 | 31 | 1 | 0.1 % | 20.0 | 0.09 | 3.80 → 3.69 |
| pluto_1 | sim | 0.2 / 0.2 / 0.3 | 34 / 66 / 68 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.11 | 4.10 → 3.91 |
| pluto_2 | sim | 0.2 / 0.3 / 0.3 | 34 / 64 / 68 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.12 | 4.10 → 4.10 |
| pluto_3 | sim | 0.2 / 0.3 / 0.4 | 35 / 64 / 68 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.11 | 4.10 → 3.91 |

## Separation between drones

From the recorded poses at 10 Hz, while both drones report an airborne state. Repel radius 0.50 m, emergency landing below 0.25 m.

| Pair | Min 3D (m) | at (s) | Min horizontal (m) | Mean 3D (m) | 5th pct 3D (m) | Time < repel (s) | Time < critical (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 – pluto_1 | 0.519 | 55.9 | 0.517 | 0.824 | 0.636 | 0.0 | 0.0 |
| pluto_0 – pluto_2 | 0.623 | 49.7 | 0.606 | 0.804 | 0.641 | 0.0 | 0.0 |
| pluto_0 – pluto_3 | 0.712 | 27.1 | 0.712 | 1.057 | 0.759 | 0.0 | 0.0 |
| pluto_1 – pluto_2 | 0.765 | 22.4 | 0.764 | 1.044 | 0.773 | 0.0 | 0.0 |
| pluto_1 – pluto_3 | 0.649 | 42.6 | 0.647 | 0.741 | 0.660 | 0.0 | 0.0 |
| pluto_2 – pluto_3 | 1.308 | 29.1 | 1.308 | 1.629 | 1.311 | 0.0 | 0.0 |

Safety monitor: minimum separation 0.575 m over 1719 messages; 0 freeze, 1 bring-closer and 0 emergency-landing events.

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
