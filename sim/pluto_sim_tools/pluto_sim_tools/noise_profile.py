"""
Noise profiles (doc 04 section 6): load a profile YAML and draw the per-drone constants for one run.

    prof = load("nominal")                     # name (installed config/noise/<name>.yaml) or a path
    d = per_drone(prof, drone_id=1, seed=7)    # dict with:
        d["sitl"]          key/values for the magis_sitl --params file (simulated chips)
        d["disturbances"]  Gazebo bridge / motor-model overrides (generate_pluto_sdf disturbances=)
        d["wifi"], d["camera"]  link / camera parameters (+ per-drone seed)

Pure Python (no ROS). Same (profile, seed) -> same drones.
"""
import math
import os
import random

import yaml


def profile_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("pluto_sim_tools"), "config", "noise")
    except Exception:  # source tree / tests
        return os.path.join(os.path.dirname(__file__), "..", "config", "noise")


def load(name_or_path):
    path = name_or_path
    if not os.path.isfile(path):
        path = os.path.join(profile_dir(), f"{name_or_path}.yaml")
    with open(path) as f:
        prof = yaml.safe_load(f)
    prof.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    prof["_path"] = os.path.abspath(path)
    return prof


def per_drone(prof, drone_id, seed=0):
    rng = random.Random(f"{prof.get('name')}-{seed}-{drone_id}")
    g = lambda s: rng.gauss(0.0, s) if s else 0.0  # noqa: E731
    imu, baro, trim = prof.get("imu", {}), prof.get("baro", {}), prof.get("trim_deg", {})
    tr = [math.radians(trim.get("mean", 0.0) + g(trim.get("sigma", 0.0))) for _ in range(2)]
    gb = imu.get("gyro_bias_dps_sigma", 0.0)
    sitl = {
        "gyro_noise_dps": imu.get("gyro_noise_dps", 0.015),
        "gyro_bias_dps": [round(g(gb), 5) for _ in range(3)],
        "gyro_bias_rw_dps": imu.get("gyro_bias_rw_dps", 0.0),
        "accel_noise_g": imu.get("accel_noise_g", 0.00023),
        # trim error: accelerometer reads a tilt that is not there -> firmware levels to a real tilt
        "accel_bias_g": [round(math.tan(tr[0]), 6), round(math.tan(tr[1]), 6), 0.0],
        "accel_bias_rw_g": imu.get("accel_bias_rw_g", 0.0),
        "baro_noise_pa": baro.get("noise_pa", 1.6),
        "baro_drift_rw_m": baro.get("drift_rw_m", 0.0),
        "baro_ground_bias_m": baro.get("ground_bias_m", 0.0),
        "baro_ground_scale_m": baro.get("ground_scale_m", 0.3),
        "rng_seed": rng.randrange(1, 2_000_000_000),
    }
    mot, hov, bat, wind = prof.get("motors", {}), prof.get("hover_throttle", {}), prof.get("battery", {}), prof.get("wind", {})
    # profile values are THRUST gains; the bridge scales rotor speed, thrust ~ omega^2 -> sqrt
    common = max(0.5, 1.0 + g(hov.get("sigma_rel", 0.0)))
    gains = [math.sqrt(max(0.5, common * (1.0 + g(mot.get("gain_sigma", 0.0))))) for _ in range(4)]
    tau = mot.get("tau_s", 0.0) or None
    soc = bat.get("soc_start", 0.95) + g(bat.get("soc_sigma", 0.0))
    dist = {
        "motor_gains": " ".join(f"{v:.4f}" for v in gains),
        "wind_sigma_mps2": wind.get("sigma_mps2", 0.0),
        "wind_corr_s": wind.get("corr_time_s", 1.0),
        "wind_z_ratio": wind.get("z_ratio", 0.3),
        "wind_seed": rng.randrange(1, 2_000_000_000),
        "tau_up": tau,
        "tau_down": (tau * 1.5) if tau else None,
        "soc_start": round(min(1.0, max(0.3, soc)), 3),
    }
    return {
        "sitl": sitl,
        "disturbances": dist,
        "trim_deg": [round(math.degrees(t), 3) for t in tr],
        "wifi": dict(prof.get("wifi", {}), seed=rng.randrange(1, 2_000_000_000)),
        "camera": dict(prof.get("camera", {}), seed=rng.randrange(1, 2_000_000_000)),
    }


def write_sitl_params(path, sitl):
    """magis_sitl --params format: 'key: value', vectors as 'a, b, c'."""
    with open(path, "w") as f:
        f.write("# generated from a noise profile by pluto_sim_tools.noise_profile\n")
        for k, v in sitl.items():
            if isinstance(v, (list, tuple)):
                v = ", ".join(str(x) for x in v)
            f.write(f"{k}: {v}\n")
