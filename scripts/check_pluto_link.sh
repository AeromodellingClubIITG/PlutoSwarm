#!/usr/bin/env bash
# Compare the four configured hosts with their gateway. No ROS commands.
set -eu
duration=${1:-120}
config=${2:-"$HOME/.ros/pluto_gcs/runs/20261212-212829/hardware_config.yaml"}
[[ $duration =~ ^[1-9][0-9]*$ ]] || { echo 'Use a positive duration in seconds' >&2; exit 1; }
hosts=$(python3 - "$config" <<'PY'
import ipaddress, sys, yaml
with open(sys.argv[1]) as f:
    drones = yaml.safe_load(f)['drones']
for drone in drones:
    print('pluto_' + str(int(drone['id'])), ipaddress.IPv4Address(drone['host']))
PY
)
first=$(awk 'NR==1 {print $2}' <<<"$hosts")
route=$(ip -4 route get "$first")
iface=$(awk 'NR==1 {for(i=1;i<NF;i++) if($i=="dev") print $(i+1)}' <<<"$route")
gateway=$(ip -4 route show default dev "$iface" | awk '$2=="via" {print $3;exit}')
echo "$route"
if [[ -n $gateway ]]; then
    hosts+=$'\n'"gateway $gateway"
else
    echo "No default gateway on $iface. Checking drone addresses only."
fi
echo "$hosts"
if [[ ${DRY_RUN:-0} == 1 ]]; then exit 0; fi
while read -r name addr; do
    path=$(ip -4 route get "$addr")
    if [[ " $path " == *" via "* || " $path " != *" dev $iface "* ]]; then
        echo "$name is not directly connected on $iface. Check the drone Wi-Fi and address before testing." >&2
        exit 1
    fi
done <<< "$hosts"
out=$(mktemp -d "$HOME/pluto-link-$(date +%Y%m%d-%H%M%S)-XXXX")
echo "Saving logs to $out"
printf '%s\n' "$route" "$hosts" > "$out/targets.txt"
while read -r name addr; do
    LC_ALL=C ping -4 -n -I "$iface" -D -O -i 0.25 -w "$duration" "$addr" > "$out/$name.log" 2>&1 &
done <<< "$hosts"
wait
for log in "$out"/*.log; do
    echo "$(basename "$log")"
    tail -n 3 "$log"
done
