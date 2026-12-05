#!/usr/bin/env bash
# Stage-2 baseline test for the TEMPORARY gz_velocity backend (Gazebo MulticopterVelocityControl,
# NOT Magis V2). Adapted from the provided pluto_gazebo/tools/flight_test.sh to the per-drone
# namespace. Requires a running sim:
#   ros2 launch pluto_gz_sim sim.launch.py backend:=gz_velocity gui:=false
# Usage: flight_test_gz_velocity.sh [drone_id]
set -u
N=${1:-1}
NS=pluto_${N}
pose() {
  gz topic -e -t /${NS}/ground_truth/odom -n 1 | tr '\n' ' ' |
    grep -oE 'position \{[^}]*\}' | head -1 | tr -s ' ' | sed 's/position/P/'
}
tw() { gz topic -t /${NS}/gazebo/command/twist -m gz.msgs.Twist -p "$1"; }
z() { pose | grep -oE 'z: [-0-9.e]+' | awk '{print $2}'; }

echo "t=0 ground: $(pose)"
gz topic -t /${NS}/enable -m gz.msgs.Boolean -p 'data: true'
tw 'linear: {z: 0.5}'; for s in 1 2 3; do sleep 1; echo "climb ${s}s: $(pose)"; done
Z_CLIMB=$(z)
tw ' ';                   for s in 1 2 3; do sleep 1; echo "hover ${s}s: $(pose)"; done
tw 'linear: {x: 0.5}';    for s in 1 2; do sleep 1; echo "fwd ${s}s:   $(pose)"; done
tw 'linear: {y: 0.5}';    for s in 1 2; do sleep 1; echo "left ${s}s:  $(pose)"; done
tw 'angular: {z: 0.5}';   for s in 1 2; do sleep 1; echo "yaw ${s}s:   $(pose)"; done
tw 'linear: {z: -0.4}';   for s in 1 2 3 4 5; do sleep 1; echo "descend ${s}s: $(pose)"; done
Z_END=$(z)
tw ' '
gz topic -t /${NS}/enable -m gz.msgs.Boolean -p 'data: false'
echo
ok=1
awk -v z="$Z_CLIMB" 'BEGIN{exit !(z > 0.8)}' && echo "[PASS] climbed (z=$Z_CLIMB)" || { echo "[FAIL] climb (z=$Z_CLIMB)"; ok=0; }
awk -v z="$Z_END" 'BEGIN{exit !(z < 0.15)}' && echo "[PASS] descended/landed (z=$Z_END)" || { echo "[FAIL] landing (z=$Z_END)"; ok=0; }
[ $ok = 1 ]
