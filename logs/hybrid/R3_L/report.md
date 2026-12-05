# Flight report — mission 1

Started 2026-12-05T04:10:59, recorded 57.6 s.

| Drone | Type | Pose samples | Setpoint samples | Camera samples | State samples |
| --- | --- | ---: | ---: | ---: | ---: |
| pluto_0 | real | 3010 | 800 | 0 | 1152 |
| pluto_1 | sim | 2402 | 800 | 2402 | 1153 |
| pluto_2 | sim | 2401 | 800 | 2401 | 1153 |
| pluto_3 | sim | 2401 | 800 | 2401 | 1152 |

## Phases

| Phase | Start (s) | End (s) | Duration (s) |
| --- | ---: | ---: | ---: |
| preflight | 0.0 | 6.2 | 6.2 |
| ready | 6.2 | 15.1 | 8.9 |
| transit | 15.1 | 33.1 | 18.0 |
| wave | 33.1 | 48.1 | 15.0 |
| land | 48.1 | 57.6 | 9.5 |

## Tracking error (commanded setpoint vs achieved pose)

*Same-instant*: pose(t) − setpoint(t). *Lag-compensated*: pose(t) − setpoint(t − lag), with the lag (response delay) per axis that minimises the RMS error, searched over 0–1.5 s. The lag is not estimated on an axis whose setpoint barely moves (std < 5 cm); there both errors are the same. All errors in cm.

| Drone | Axis | Lag (s) | Same-instant RMS | P95 | Max | Lag-comp. RMS | P95 | Max | Bias |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 | X | 0.06 | 4.2 | 8.5 | 14.9 | 4.2 | 8.5 | 14.9 | -0.5 |
| pluto_0 | Y | n/a (static) | 3.8 | 7.8 | 9.4 | 3.8 | 7.8 | 9.4 | -2.4 |
| pluto_0 | Z | 0.36 | 8.0 | 17.5 | 22.0 | 6.1 | 11.1 | 14.3 | -1.8 |
| pluto_0 | **XY** | | **5.7** | 9.8 | 15.0 | **5.7** | 9.8 | 15.0 | |
| pluto_0 | **3D** | | **9.9** | 18.4 | 22.9 | **8.4** | 12.9 | 19.7 | |
| pluto_1 | X | 0.04 | 0.4 | 0.7 | 1.1 | 0.4 | 0.8 | 1.3 | 0.0 |
| pluto_1 | Y | 0.00 | 0.6 | 1.1 | 1.5 | 0.6 | 1.1 | 1.5 | -0.0 |
| pluto_1 | Z | 0.00 | 5.0 | 8.7 | 10.8 | 5.0 | 8.7 | 10.8 | -2.2 |
| pluto_1 | **XY** | | **0.8** | 1.2 | 1.6 | **0.8** | 1.2 | 1.6 | |
| pluto_1 | **3D** | | **5.0** | 8.7 | 10.8 | **5.0** | 8.7 | 10.8 | |
| pluto_2 | X | n/a (static) | 0.5 | 0.7 | 0.9 | 0.5 | 0.7 | 0.9 | 0.0 |
| pluto_2 | Y | 0.00 | 0.6 | 1.0 | 1.3 | 0.6 | 1.0 | 1.3 | -0.0 |
| pluto_2 | Z | 0.00 | 5.1 | 8.8 | 10.0 | 5.1 | 8.8 | 10.0 | -2.0 |
| pluto_2 | **XY** | | **0.7** | 1.2 | 1.4 | **0.7** | 1.2 | 1.4 | |
| pluto_2 | **3D** | | **5.2** | 8.8 | 10.0 | **5.2** | 8.8 | 10.0 | |
| pluto_3 | X | 0.02 | 0.5 | 0.9 | 1.2 | 0.5 | 0.9 | 1.2 | -0.0 |
| pluto_3 | Y | 0.00 | 0.5 | 0.9 | 1.0 | 0.5 | 0.9 | 1.0 | 0.1 |
| pluto_3 | Z | 0.00 | 5.2 | 9.4 | 11.2 | 5.2 | 9.4 | 11.2 | -2.4 |
| pluto_3 | **XY** | | **0.7** | 1.2 | 1.6 | **0.7** | 1.2 | 1.5 | |
| pluto_3 | **3D** | | **5.2** | 9.5 | 11.2 | **5.2** | 9.5 | 11.2 | |

### 3D RMS error by phase (cm, same-instant / lag-compensated)

| Drone | transit | wave | land |
| --- | ---: | ---: | ---: |
| pluto_0 | 9.5 / 9.7 | 11.5 / 6.7 | 5.8 / 8.1 |
| pluto_1 | 3.9 / 3.9 | 5.9 / 5.9 | 5.6 / 5.6 |
| pluto_2 | 4.1 / 4.1 | 5.8 / 5.8 | 6.2 / 6.2 |
| pluto_3 | 3.8 / 3.8 | 5.7 / 5.7 | 7.0 / 7.0 |

## Noise

Standard deviation about a 0.5 s centred moving mean, in cm. *Ground*: drone not in an airborne state (static on the pad, i.e. sensor noise). *Airborne*: also contains fast motion and vibration. Camera = raw ArUco pose, EKF = filtered pose.

| Drone | Signal | Ground | Airborne |
| --- | --- | ---: | ---: |
| pluto_0 | EKF X | 0.05 | 0.13 |
| pluto_0 | EKF Y | 0.06 | 0.10 |
| pluto_0 | EKF Z | 0.17 | 0.91 |
| pluto_0 | ToF range | – | 3.34 |
| pluto_0 | Firmware altitude | 0.13 | 1.15 |
| pluto_1 | Camera X | 0.00 | 0.02 |
| pluto_1 | Camera Y | 0.00 | 0.03 |
| pluto_1 | Camera Z | 0.04 | 0.57 |
| pluto_1 | EKF X | 0.00 | 0.02 |
| pluto_1 | EKF Y | 0.00 | 0.03 |
| pluto_1 | EKF Z | 0.04 | 0.57 |
| pluto_1 | Firmware altitude | 0.48 | 0.92 |
| pluto_2 | Camera X | 0.00 | 0.02 |
| pluto_2 | Camera Y | 0.00 | 0.03 |
| pluto_2 | Camera Z | 0.08 | 0.57 |
| pluto_2 | EKF X | 0.00 | 0.02 |
| pluto_2 | EKF Y | 0.00 | 0.03 |
| pluto_2 | EKF Z | 0.08 | 0.57 |
| pluto_2 | Firmware altitude | 0.60 | 0.94 |
| pluto_3 | Camera X | 0.00 | 0.02 |
| pluto_3 | Camera Y | 0.00 | 0.02 |
| pluto_3 | Camera Z | 0.06 | 0.55 |
| pluto_3 | EKF X | 0.00 | 0.02 |
| pluto_3 | EKF Y | 0.00 | 0.02 |
| pluto_3 | EKF Z | 0.06 | 0.55 |
| pluto_3 | Firmware altitude | 0.56 | 0.97 |

## MSP link

Reply time is the client's baseline (fastest recent) round trip; status age is the time since the last MSP_STATUS reply, sampled at the DroneState rate.

| Drone | Type | RTT mean / p95 / max (ms) | Status age mean / p95 / max (ms) | Lost replies | Skipped polls | Link drops | Link down | State rate (Hz) | Max state gap (s) | Battery (V) |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| pluto_0 | real | 42.2 / 42.5 / 42.7 | 63 / 122 / 222 | 0 | 2 | 0 | 0.0 % | 20.0 | 0.06 | 3.90 → 3.79 |
| pluto_1 | sim | 0.2 / 0.4 / 0.4 | 34 / 65 / 72 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 4.10 |
| pluto_2 | sim | 0.2 / 0.3 / 0.3 | 34 / 65 / 69 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 4.10 |
| pluto_3 | sim | 0.2 / 0.3 / 0.5 | 34 / 64 / 68 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 3.91 |

## Separation between drones

From the recorded poses at 10 Hz, while both drones report an airborne state. Repel radius 0.50 m, emergency landing below 0.25 m.

| Pair | Min 3D (m) | at (s) | Min horizontal (m) | Mean 3D (m) | 5th pct 3D (m) | Time < repel (s) | Time < critical (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 – pluto_1 | 0.606 | 46.0 | 0.603 | 0.761 | 0.630 | 0.0 | 0.0 |
| pluto_0 – pluto_2 | 0.633 | 16.8 | 0.573 | 1.121 | 0.675 | 0.0 | 0.0 |
| pluto_0 – pluto_3 | 0.611 | 41.0 | 0.610 | 0.716 | 0.634 | 0.0 | 0.0 |
| pluto_1 – pluto_2 | 0.641 | 39.6 | 0.572 | 0.717 | 0.651 | 0.0 | 0.0 |
| pluto_1 – pluto_3 | 1.272 | 24.1 | 1.271 | 1.323 | 1.278 | 0.0 | 0.0 |
| pluto_2 – pluto_3 | 1.406 | 8.4 | 1.406 | 1.796 | 1.415 | 0.0 | 0.0 |

Safety monitor: minimum separation 0.606 m over 1729 messages; 0 freeze, 1 bring-closer and 0 emergency-landing events.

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
