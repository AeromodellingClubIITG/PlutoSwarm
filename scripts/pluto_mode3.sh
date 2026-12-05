#!/usr/bin/env bash
set -euo pipefail

HOST="192.168.4.1"
PORT="23"
IFACE=""
INTERACTIVE=0
CMDS=()

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Put a Pluto drone (AP mode 192.168.4.1:23) into Wi-Fi mode 3, binding to the
Wi-Fi interface on 192.168.4.x so a second Wi-Fi module does not interfere.

Options:
  -i, --iface IFACE   Wi-Fi interface connected to the Pluto AP (auto-detected)
  -H, --host HOST     Target IP (default: 192.168.4.1)
  -p, --port PORT     Target port (default: 23)
  -c, --cmd CMD       Command to send (repeatable; default: "+++AT MODE 3")
  -t, --telnet        Open interactive telnet bound to the Pluto Wi-Fi interface
  -h, --help          Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -i|--iface) IFACE="$2"; shift 2 ;;
    -H|--host)  HOST="$2"; shift 2 ;;
    -p|--port)  PORT="$2"; shift 2 ;;
    -c|--cmd)   CMDS+=("$2"); shift 2 ;;
    -t|--telnet) INTERACTIVE=1; shift ;;
    -h|--help)  usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

# Auto-detect the Wi-Fi interface carrying a 192.168.4.x address.
if [[ -z "$IFACE" ]]; then
  IFACE=$(ip -o -4 addr show | awk '$4 ~ /^192\.168\.4\./ {print $2; exit}')
fi

if [[ -z "$IFACE" ]]; then
  echo "Error: no interface found with a 192.168.4.x IP. Connect one Wi-Fi module to the Pluto AP or pass -i IFACE." >&2
  exit 1
fi

SRC_IP=$(ip -o -4 addr show dev "$IFACE" | awk '{split($4,a,"/"); print a[1]; exit}')
if [[ -z "$SRC_IP" ]]; then
  echo "Error: interface $IFACE has no IPv4 address." >&2
  exit 1
fi

echo "Using interface $IFACE ($SRC_IP) -> $HOST:$PORT"

if [[ "$INTERACTIVE" -eq 1 ]]; then
  exec telnet -b "$SRC_IP" "$HOST" "$PORT"
fi

if [[ ${#CMDS[@]} -eq 0 ]]; then
  CMDS=("+++AT MODE 3")
fi

python3 - "$SRC_IP" "$HOST" "$PORT" "${CMDS[@]}" <<'PY'
import socket
import sys
import time

src_ip, host, port_s, *cmds = sys.argv[1:]
port = int(port_s)

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
    s.settimeout(3.0)
    s.bind((src_ip, 0))
    s.connect((host, port))
    for cmd in cmds:
        print(f">>> {cmd}")
        s.sendall((cmd + "\r\n").encode("ascii"))
        time.sleep(0.5)
        try:
            data = s.recv(4096)
            if data:
                print(data.decode("utf-8", errors="replace").rstrip())
        except socket.timeout:
            pass
PY
