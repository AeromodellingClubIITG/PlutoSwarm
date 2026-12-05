#!/usr/bin/env python3
"""
Monte-Carlo experiment runner (doc 04 section 5). Each run = one full launch of
`pluto_bringup swarm.launch.py ... mission:=<formation> exit_after_mission:=true` (Gazebo + 4 real Magis V2
SITLs + ground station + evaluator), headless; results = the evaluator's <run_id>_summary.json.

  # sweep: profiles x formations x methods x seeds
  ros2 run pluto_sim_tools run_experiments --profiles ideal nominal pessimistic --formations circle line --seeds 5
  # ablation: nominal with ONE error source switched to ideal at a time (which source dominates?)
  ros2 run pluto_sim_tools run_experiments --ablation --formations circle --seeds 3
  # gain sweep (same drone_manager.yaml as hardware, one key varied)
  ros2 run pluto_sim_tools run_experiments --profiles nominal pessimistic --sweep gains.kp_xy=0.8,1.0,1.3 --seeds 3
  # re-aggregate existing results
  ros2 run pluto_sim_tools run_experiments --aggregate-only --out ~/pluto_runs/exp_xxx

Seeds vary both the per-drone noise constants and the pad layout. Runs whose real-time factor fell below
--min-rtf are flagged (wall-clock parts - Wi-Fi link, MSP polling - are then too slow relative to the sim).
"""
import argparse
import copy
import csv
import glob
import itertools
import json
import os
import signal
import subprocess
import time

import yaml

from pluto_sim_tools import noise_profile

ABLATION_SOURCES = ["wifi", "imu", "trim_deg", "baro", "camera", "motors", "hover_throttle", "battery", "wind"]


def share(pkg, *p):
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory(pkg), *p)


def make_ablation_profiles(out):
    nom, ide = noise_profile.load("nominal"), noise_profile.load("ideal")
    paths = {}
    for src in ABLATION_SOURCES:
        p = copy.deepcopy(nom)
        p.pop("_path", None)
        p[src] = copy.deepcopy(ide.get(src, {}))
        p["name"] = f"nominal_no_{src}"
        path = os.path.join(out, "profiles", f"{p['name']}.yaml")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            yaml.safe_dump(p, f, sort_keys=False)
        paths[p["name"]] = path
    return paths


def make_dm_variant(out, key, value):
    with open(share("pluto_rc_interface", "config", "drone_manager.yaml")) as f:
        d = yaml.safe_load(f)
    params = d["/**/drone_manager"]["ros__parameters"]
    if key not in params:
        raise ValueError(f"Unknown drone_manager setting for gain sweep: {key}")
    params[key] = type(params[key])(value)
    path = os.path.join(out, "params", f"drone_manager_{key}_{value}.yaml")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        yaml.safe_dump(d, f, sort_keys=False)
    return path


def run_one(out, run_id, profile, seed, formation, method, extra, timeout, wave_dur, log_dir):
    summary = os.path.join(out, f"{run_id}_summary.json")
    if os.path.exists(summary):
        print(f"  [skip] {run_id} (exists)")
        return summary
    cfg = share("pluto_gz_sim", "config", "room_4_camera.yaml")
    cmd = ["ros2", "launch", "pluto_gz_sim", "sim.launch.py", f"config:={cfg}", "managers:=true",
           "gui:=false", "camera_window:=false", f"noise:={profile}",
           f"seed:={seed}", f"spawn_seed:={1000 + seed}", f"mission:={formation}", f"method:={method}",
           "exit_after_mission:=true", f"run_id:={run_id}", f"out_dir:={out}", f"wave_dur:={wave_dur}"] + extra
    log = open(os.path.join(log_dir, f"{run_id}.log"), "w")
    t0 = time.time()
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        p.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        print(f"  [timeout] {run_id} after {timeout} s")
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            if p.poll() is not None:
                break
            try:
                if sig == signal.SIGINT:
                    # Let the launcher shut its nodes down in order so they can write the report.
                    p.send_signal(sig)
                else:
                    os.killpg(p.pid, sig)
                p.wait(timeout=8 if sig == signal.SIGINT else 3)
            except subprocess.TimeoutExpired:
                continue
            except ProcessLookupError:
                break
        p.wait()
        log.close()
    print(f"  {run_id}: {time.time() - t0:.0f} s, summary {'OK' if os.path.exists(summary) else 'MISSING'}")
    return summary if os.path.exists(summary) else None


def load_rows(out):
    rows = []
    for path in sorted(glob.glob(os.path.join(out, "*_summary.json"))):
        with open(path) as f:
            s = json.load(f)
        ov, meta = s.get("overall") or {}, s.get("meta", {})
        g = lambda k, sub="rms": (ov.get(k) or {}).get(sub)  # noqa: E731
        rows.append({
            "run_id": s["run_id"], "variant": meta.get("variant", ""), "noise": meta.get("noise_name", meta.get("noise")),
            "formation": meta.get("mission"), "method": meta.get("method"), "seed": meta.get("seed"),
            "completed": s.get("phase_end") == "done", "samples": s.get("samples"), "rtf": s.get("rtf"),
            "e_tot_xy_rms_cm": _cm(g("e_tot_xy")), "e_tot_z_rms_cm": _cm(g("e_tot_z")),
            "e_tot_p95_cm": _cm(g("e_tot", "p95")), "e_tot_max_cm": _cm(g("e_tot", "max")),
            "pct_within_10cm": ov.get("pct_within_tol"),
            "e_track_xy_rms_cm": _cm(g("e_track_xy")), "e_loc_xy_rms_cm": _cm(g("e_loc_xy")),
            "e_loc_z_rms_cm": _cm(g("e_loc_z")), "shape_rms_cm": _cm(g("shape_rms")),
            "min_sep_m": ov.get("min_sep_m"), "fov_margin_min_cm": _cm(ov.get("fov_margin_min")),
            "lost_events": ov.get("lost_events"), "freeze_events": ov.get("freeze_events"),
            "wave_phase_err_deg_max": ov.get("wave_phase_err_deg_max"),
        })
    return rows


def _cm(v):
    return None if v is None else round(100.0 * v, 2)


def aggregate(out, min_rtf):
    rows = load_rows(out)
    if not rows:
        print("no summaries found")
        return
    with open(os.path.join(out, "results.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    groups = {}
    for r in rows:
        groups.setdefault((r["variant"] or r["noise"], r["formation"], r["method"]), []).append(r)
    cols = ["e_tot_xy_rms_cm", "e_tot_z_rms_cm", "e_tot_p95_cm", "pct_within_10cm", "e_loc_xy_rms_cm",
            "e_loc_z_rms_cm", "min_sep_m", "fov_margin_min_cm", "lost_events"]
    lines = ["| variant / profile | formation | method | runs (done) | " + " | ".join(cols) + " | low RTF |",
             "|" + "---|" * (len(cols) + 5)]
    for (v, fm, m), rs in sorted(groups.items(), key=lambda x: tuple(str(y) for y in x[0])):
        cells = []
        for c in cols:
            vals = [r[c] for r in rs if r[c] is not None]
            if not vals:
                cells.append("-")
            elif c in ("min_sep_m", "fov_margin_min_cm"):
                cells.append(f"{min(vals):.2f}")
            elif c == "lost_events":
                cells.append(str(sum(vals)))
            else:
                mean = sum(vals) / len(vals)
                cells.append(f"{mean:.1f}" + (f" (max {max(vals):.1f})" if len(vals) > 1 else ""))
        low = sum(1 for r in rs if r["rtf"] is not None and r["rtf"] < min_rtf)
        lines.append(f"| {v} | {fm} | {m} | {len(rs)} ({sum(r['completed'] for r in rs)}) | " + " | ".join(cells) + f" | {low} |")
    table = "\n".join(lines)
    with open(os.path.join(out, "results.md"), "w") as f:
        f.write(table + "\n")
    print("\n" + table)
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, 3, figsize=(16, 5))
        keys = sorted(groups, key=lambda x: tuple(str(y) for y in x))
        labels = [f"{k[0]}\n{k[1]} m{k[2]}" for k in keys]
        for ax, c, t in zip(axs, ("e_tot_xy_rms_cm", "e_tot_z_rms_cm", "pct_within_10cm"),
                            ("RMS horizontal error (cm)", "RMS vertical error (cm)", "% time within 10 cm")):
            ax.boxplot([[r[c] for r in groups[k] if r[c] is not None] or [float("nan")] for k in keys], labels=labels)
            ax.set_title(t)
            ax.tick_params(axis="x", labelrotation=60, labelsize=7)
            ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, "results_boxplots.png"), dpi=120)
        print(f"\n{out}/results.csv, results.md, results_boxplots.png")
    except Exception as e:  # noqa: BLE001
        print(f"(plots skipped: {e})")


def main():
    ap = argparse.ArgumentParser(description="Monte-Carlo sweeps of the full SITL swarm")
    ap.add_argument("--profiles", nargs="+", default=["ideal", "nominal", "pessimistic"])
    ap.add_argument("--formations", nargs="+", default=["circle", "line"])
    ap.add_argument("--methods", nargs="+", default=["2"])
    ap.add_argument("--seeds", type=int, default=3, help="seeds 0..N-1")
    ap.add_argument("--seed-start", type=int, default=0)
    ap.add_argument("--ablation", action="store_true", help="nominal with one source -> ideal at a time")
    ap.add_argument("--sweep", default="", help="drone_manager param sweep: key=v1,v2,...")
    ap.add_argument("--wave-dur", default="12.0")
    ap.add_argument("--timeout", type=float, default=420.0, help="s per run")
    ap.add_argument("--min-rtf", type=float, default=0.9)
    ap.add_argument("--out", default=os.path.expanduser(time.strftime("~/pluto_runs/exp_%Y%m%d_%H%M%S")))
    ap.add_argument("--aggregate-only", action="store_true")
    ap.add_argument("--extra", nargs="*", default=[], help="extra launch args, e.g. headless_rendering:=false")
    a = ap.parse_args()
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    if a.aggregate_only:
        aggregate(out, a.min_rtf)
        return
    log_dir = os.path.join(out, "logs")
    os.makedirs(log_dir, exist_ok=True)

    variants = []   # (variant label, profile name/path, extra launch args)
    if a.ablation:
        variants.append(("nominal", "nominal", []))
        for name, path in make_ablation_profiles(out).items():
            variants.append((name, path, []))
    elif a.sweep:
        key, vals = a.sweep.split("=", 1)
        for prof in a.profiles:
            for v in vals.split(","):
                variants.append((f"{prof}_{key}={v}", prof, [f"drone_manager_params:={make_dm_variant(out, key, v)}"]))
    else:
        variants = [(p, p, []) for p in a.profiles]

    runs = list(itertools.product(variants, a.formations, a.methods, range(a.seed_start, a.seed_start + a.seeds)))
    print(f"{len(runs)} runs -> {out}")
    for k, ((label, prof, extra), fm, m, seed) in enumerate(runs, 1):
        safe = label.replace("/", "_").replace("=", "-")
        run_id = f"{safe}_{fm}_m{m}_s{seed}"
        print(f"[{k}/{len(runs)}] {run_id}")
        s = run_one(out, run_id, prof, seed, fm, m, extra + a.extra, a.timeout, a.wave_dur, log_dir)
        if s:   # label the summary with the variant for aggregation
            with open(s) as f:
                d = json.load(f)
            d.setdefault("meta", {}).update({"variant": label, "noise_name": os.path.basename(str(prof)).replace(".yaml", "")})
            with open(s, "w") as f:
                json.dump(d, f, indent=2)
    aggregate(out, a.min_rtf)


if __name__ == "__main__":
    main()
