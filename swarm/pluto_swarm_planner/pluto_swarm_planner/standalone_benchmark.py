#!/usr/bin/env python3
"""
Standalone Benchmark & Trajectory Verification Suite for Pluto Swarm Planner
Verifies all 3 De-confliction Methods across identical floor starts.
"""

import argparse
import sys
import numpy as np

try:
    from .unified_planner import UnifiedSwarmPlanner
except ImportError:
    from pluto_swarm_planner.unified_planner import UnifiedSwarmPlanner


def main():
    print("=" * 70)
    print("   PLUTO 1.2 SWARM TRAJECTORY ARCHITECTURE - STANDALONE BENCHMARK   ")
    print("=" * 70)

    parser = argparse.ArgumentParser(description="Offline safety benchmark of all planner methods")
    parser.add_argument("--count", type=int, default=4, help="Number of drones (default: 4)")
    parser.add_argument("--task", type=str, default="circle", choices=["circle", "line"])
    args = parser.parse_args()

    N = args.count
    d_safe = 0.40
    planner = UnifiedSwarmPlanner(num_drones=N, arena_L=3.6, arena_W=3.6, d_safe=d_safe)

    # Same layout as pluto_gz_sim/config/swarm_<N>.yaml: 1 m grid, ceil(sqrt(N)) columns, row-major.
    cols = int(np.ceil(np.sqrt(N)))
    starts = np.array([[float(i % cols), float(i // cols), 0.0] for i in range(N)])

    print(f"\nInitial Spawn Coordinates ({N} Drones, task {args.task}):")
    for i in range(N):
        print(f"  Drone {i+1}: ({starts[i, 0]:.2f}, {starts[i, 1]:.2f}, {starts[i, 2]:.2f})")

    results = {}
    methods = [
        (1, "Method 1: Sequential Priority Splines + Midpoint Nudge"),
        (2, "Method 2: Altitude-Stratified Z-Slice Routing"),
        (3, "Method 3: Follow-The-Leader Daisy-Chain Pipeline")
    ]

    for m_id, m_name in methods:
        print(f"\nEvaluating {m_name}...")
        plan = planner.plan(method=m_id, task=args.task, init_pos=starts, T_wave=10.0, wave_amp=0.20)
        safety = plan["safety"]
        min_d = safety["min_dist"]
        is_safe = safety["is_safe"]
        total_time = plan["times"][-1]

        results[m_id] = {
            "name": m_name,
            "min_dist": min_d,
            "is_safe": is_safe,
            "duration": total_time
        }
        status = "PASS" if is_safe else "FAIL"
        print(f"  -> Min Inter-Drone Distance: {min_d:.3f} m  (Threshold >= {d_safe:.2f} m) [{status}]")
        print(f"  -> Total Mission Duration:    {total_time:.2f} s")
        for w in plan.get("warnings", []):
            print(f"  -> [WARN] {w}")

    print("\n" + "=" * 70)
    print("                        SUMMARY TABLE                        ")
    print("=" * 70)
    print(f"{'Method':<35} | {'Min Dist (m)':<14} | {'Duration (s)':<12} | {'Result':<8}")
    print("-" * 70)
    all_pass = True
    for m_id, res in results.items():
        status = "PASS" if res["is_safe"] else "FAIL"
        if not res["is_safe"]:
            all_pass = False
        print(f"{res['name'][:35]:<35} | {res['min_dist']:<14.3f} | {res['duration']:<12.2f} | [{status}]")
    print("=" * 70)

    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
