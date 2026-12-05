#!/usr/bin/env bash
# Headless flight test: climb, hover, fly forward, yaw, hover. Prints pose samples.
source /opt/ros/jazzy/setup.bash
HERE="$(cd "$(dirname "$0")/.." && pwd)"; export GZ_SIM_RESOURCE_PATH="$HERE/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -s -r $HERE/worlds/pluto_world.sdf > /tmp/pluto_gz_server.log 2>&1 &
GZ=$!
trap 'kill $GZ 2>/dev/null; pkill -f "[g]z sim -s" 2>/dev/null' EXIT
for i in $(seq 1 60); do gz topic -l 2>/dev/null | grep -q /pluto/gazebo/command/twist && break; sleep 1; done
gz topic -l | grep -E "pluto" | sort
pose() { gz topic -e -t /model/pluto/odometry -n 1 | tr '\n' ' ' | grep -oE 'position \{[^}]*\}|orientation \{[^}]*\}' | tr -s ' ' | sed 's/position/P/;s/orientation/Q/' | tr '\n' ' '; echo; }
tw() { gz topic -t /pluto/gazebo/command/twist -m gz.msgs.Twist -p "$1"; }
echo "t=0 ground:"; pose
gz topic -t /pluto/enable -m gz.msgs.Boolean -p 'data: true'
tw 'linear: {z: 0.5}'; for s in 1 2 3; do sleep 1; echo "climb $s s:"; pose; done
tw ' '; for s in 1 2 3; do sleep 1; echo "hover $s s:"; pose; done
tw 'linear: {x: 0.5}'; for s in 1 2 3; do sleep 1; echo "fwd $s s:"; pose; done
tw 'angular: {z: 0.5}'; for s in 1 2; do sleep 1; echo "yaw $s s:"; pose; done
tw ' '; sleep 2; echo "hover end:"; pose
grep -iE "error|warn" /tmp/pluto_gz_server.log | head
