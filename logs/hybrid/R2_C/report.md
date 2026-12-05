# Flight report — mission 1

Started 2026-12-04T04:05:30, recorded 64.3 s.

| Drone | Type | Pose samples | Setpoint samples | Camera samples | State samples |
| --- | --- | ---: | ---: | ---: | ---: |
| pluto_0 | real | 3314 | 800 | 0 | 1286 |
| pluto_1 | sim | 2677 | 800 | 2677 | 1285 |
| pluto_2 | sim | 2677 | 800 | 2677 | 1285 |
| pluto_3 | sim | 2678 | 800 | 2678 | 1285 |

## Phases

| Phase | Start (s) | End (s) | Duration (s) |
| --- | ---: | ---: | ---: |
| preflight | 0.0 | 6.6 | 6.6 |
| ready | 6.6 | 23.6 | 17.0 |
| transit | 23.6 | 41.6 | 18.0 |
| wave | 41.6 | 56.6 | 15.0 |
| land | 56.6 | 64.3 | 7.7 |

## Tracking error (commanded setpoint vs achieved pose)

*Same-instant*: pose(t) − setpoint(t). *Lag-compensated*: pose(t) − setpoint(t − lag), with the lag (response delay) per axis that minimises the RMS error, searched over 0–1.5 s. The lag is not estimated on an axis whose setpoint barely moves (std < 5 cm); there both errors are the same. All errors in cm.

| Drone | Axis | Lag (s) | Same-instant RMS | P95 | Max | Lag-comp. RMS | P95 | Max | Bias |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 | X | 0.18 | 6.8 | 13.7 | 22.2 | 6.5 | 13.4 | 18.7 | -4.9 |
| pluto_0 | Y | 0.18 | 6.0 | 11.9 | 13.6 | 5.8 | 11.8 | 14.6 | 0.1 |
| pluto_0 | Z | 0.72 | 11.1 | 24.5 | 32.8 | 4.9 | 11.0 | 14.1 | 0.5 |
| pluto_0 | **XY** | | **9.1** | 16.2 | 23.5 | **8.7** | 15.1 | 19.3 | |
| pluto_0 | **3D** | | **14.4** | 27.9 | 33.0 | **10.0** | 16.3 | 20.0 | |
| pluto_1 | X | 0.00 | 1.3 | 3.2 | 5.2 | 1.3 | 3.2 | 5.2 | -0.1 |
| pluto_1 | Y | 0.00 | 1.2 | 2.7 | 4.8 | 1.2 | 2.7 | 4.8 | 0.1 |
| pluto_1 | Z | 0.00 | 6.7 | 10.8 | 12.3 | 6.7 | 10.8 | 12.3 | -5.0 |
| pluto_1 | **XY** | | **1.8** | 4.1 | 5.6 | **1.8** | 4.1 | 5.6 | |
| pluto_1 | **3D** | | **6.9** | 11.0 | 12.6 | **6.9** | 11.0 | 12.6 | |
| pluto_2 | X | 0.00 | 1.5 | 3.4 | 6.2 | 1.5 | 3.4 | 6.2 | 0.1 |
| pluto_2 | Y | 0.00 | 1.2 | 2.3 | 5.4 | 1.2 | 2.3 | 5.4 | -0.1 |
| pluto_2 | Z | 0.00 | 6.4 | 10.6 | 12.3 | 6.4 | 10.6 | 12.3 | -4.7 |
| pluto_2 | **XY** | | **1.9** | 4.4 | 6.2 | **1.9** | 4.4 | 6.2 | |
| pluto_2 | **3D** | | **6.7** | 10.9 | 12.7 | **6.7** | 10.9 | 12.7 | |
| pluto_3 | X | 0.00 | 1.2 | 2.5 | 4.7 | 1.2 | 2.5 | 4.7 | 0.0 |
| pluto_3 | Y | 0.00 | 1.4 | 3.4 | 5.8 | 1.4 | 3.4 | 5.8 | 0.1 |
| pluto_3 | Z | 0.00 | 6.5 | 10.9 | 11.6 | 6.5 | 10.9 | 11.6 | -4.6 |
| pluto_3 | **XY** | | **1.8** | 4.3 | 5.9 | **1.8** | 4.3 | 5.9 | |
| pluto_3 | **3D** | | **6.7** | 11.0 | 12.4 | **6.7** | 11.0 | 12.4 | |

### 3D RMS error by phase (cm, same-instant / lag-compensated)

| Drone | transit | wave | land |
| --- | ---: | ---: | ---: |
| pluto_0 | 8.6 / 8.5 | 20.9 / 11.6 | 6.7 / 9.9 |
| pluto_1 | 5.4 / 5.4 | 8.1 / 8.1 | 7.6 / 7.6 |
| pluto_2 | 5.0 / 5.0 | 7.9 / 7.9 | 7.5 / 7.5 |
| pluto_3 | 4.7 / 4.7 | 8.1 / 8.1 | 7.9 / 7.9 |

## Noise

Standard deviation about a 0.5 s centred moving mean, in cm. *Ground*: drone not in an airborne state (static on the pad, i.e. sensor noise). *Airborne*: also contains fast motion and vibration. Camera = raw ArUco pose, EKF = filtered pose.

| Drone | Signal | Ground | Airborne |
| --- | --- | ---: | ---: |
| pluto_0 | EKF X | 0.08 | 0.29 |
| pluto_0 | EKF Y | 0.06 | 0.26 |
| pluto_0 | EKF Z | 0.07 | 0.51 |
| pluto_0 | ToF range | 0.13 | 1.26 |
| pluto_0 | Firmware altitude | 0.11 | 0.48 |
| pluto_1 | Camera X | 0.00 | 0.08 |
| pluto_1 | Camera Y | 0.00 | 0.07 |
| pluto_1 | Camera Z | 0.04 | 0.72 |
| pluto_1 | EKF X | 0.00 | 0.08 |
| pluto_1 | EKF Y | 0.00 | 0.07 |
| pluto_1 | EKF Z | 0.04 | 0.72 |
| pluto_1 | Firmware altitude | 0.82 | 1.04 |
| pluto_2 | Camera X | 0.00 | 0.10 |
| pluto_2 | Camera Y | 0.00 | 0.08 |
| pluto_2 | Camera Z | 0.05 | 0.66 |
| pluto_2 | EKF X | 0.00 | 0.10 |
| pluto_2 | EKF Y | 0.00 | 0.08 |
| pluto_2 | EKF Z | 0.05 | 0.66 |
| pluto_2 | Firmware altitude | 0.56 | 1.00 |
| pluto_3 | Camera X | 0.00 | 0.07 |
| pluto_3 | Camera Y | 0.00 | 0.09 |
| pluto_3 | Camera Z | 0.05 | 0.67 |
| pluto_3 | EKF X | 0.00 | 0.07 |
| pluto_3 | EKF Y | 0.00 | 0.09 |
| pluto_3 | EKF Z | 0.05 | 0.67 |
| pluto_3 | Firmware altitude | 0.54 | 0.99 |

## MSP link

Reply time is the client's baseline (fastest recent) round trip; status age is the time since the last MSP_STATUS reply, sampled at the DroneState rate.

| Drone | Type | RTT mean / p95 / max (ms) | Status age mean / p95 / max (ms) | Lost replies | Skipped polls | Link drops | Link down | State rate (Hz) | Max state gap (s) | Battery (V) |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| pluto_0 | real | 41.9 / 41.9 / 42.1 | 62 / 117 / 225 | 0 | 2 | 0 | 0.0 % | 20.0 | 0.06 | 3.83 → 3.77 |
| pluto_1 | sim | 0.2 / 0.3 / 0.3 | 34 / 65 / 69 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 3.90 |
| pluto_2 | sim | 0.2 / 0.3 / 0.3 | 34 / 65 / 67 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 3.92 |
| pluto_3 | sim | 0.2 / 0.3 / 0.3 | 34 / 65 / 68 | 0 | 0 | 0 | 0.0 % | 20.0 | 0.06 | 4.10 → 3.92 |

## Separation between drones

From the recorded poses at 10 Hz, while both drones report an airborne state. Repel radius 0.50 m, emergency landing below 0.25 m.

| Pair | Min 3D (m) | at (s) | Min horizontal (m) | Mean 3D (m) | 5th pct 3D (m) | Time < repel (s) | Time < critical (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| pluto_0 – pluto_1 | 0.709 | 7.7 | 0.708 | 0.904 | 0.779 | 0.0 | 0.0 |
| pluto_0 – pluto_2 | 0.806 | 57.1 | 0.804 | 0.971 | 0.884 | 0.0 | 0.0 |
| pluto_0 – pluto_3 | 1.260 | 57.5 | 1.238 | 1.454 | 1.285 | 0.0 | 0.0 |
| pluto_1 – pluto_2 | 1.226 | 56.6 | 1.226 | 1.360 | 1.255 | 0.0 | 0.0 |
| pluto_1 – pluto_3 | 0.872 | 56.6 | 0.871 | 1.085 | 0.888 | 0.0 | 0.0 |
| pluto_2 – pluto_3 | 0.875 | 56.6 | 0.875 | 1.051 | 0.889 | 0.0 | 0.0 |

Safety monitor: minimum separation 0.709 m over 1928 messages; 0 freeze, 1 bring-closer and 0 emergency-landing events.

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
