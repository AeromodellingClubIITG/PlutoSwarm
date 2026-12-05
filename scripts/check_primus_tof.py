#!/usr/bin/env python3
"""Read the PRIMUS_V5 demo ToF reply over MSP/TCP."""
import argparse
import math
import time

from pluto_msp import MspClient
from pluto_msp.protocol import MSP_SONAR_ALTITUDE


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", help="Pluto IP address")
    parser.add_argument("--port", type=int, default=23)
    parser.add_argument("--duration", type=float, default=5.0,
                        help="Seconds to poll (default: 5). Use 0 to run until Ctrl+C.")
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error("--duration must be a finite, nonnegative number")

    client = MspClient(args.host, args.port)
    client.streaming = False
    received = False
    valid_samples = 0
    last_sequence = None
    stop_reason = f"Completed the {args.duration:g}-second check"
    try:
        with client:
            deadline = time.monotonic() + args.duration if args.duration else math.inf
            while client.connected and time.monotonic() < deadline:
                client.send(MSP_SONAR_ALTITUDE)
                time.sleep(0.1)
                telemetry = client.telemetry
                if telemetry.tof_sequence is None:
                    continue
                received = True
                if telemetry.tof_sequence == last_sequence:
                    continue
                last_sequence = telemetry.tof_sequence
                if telemetry.tof_mm:
                    valid_samples += 1
                    print(f"sample {last_sequence:8}  range {telemetry.tof_mm:4} mm  tilt cosine {telemetry.tof_cosine:.3f}", flush=True)
                else:
                    print(f"sample {last_sequence:8}  range invalid", flush=True)
            if not client.connected:
                raise SystemExit(f"MSP connection closed after {valid_samples} distinct valid range samples.")
    except KeyboardInterrupt:
        stop_reason = "Stopped with Ctrl+C"

    if not received:
        raise SystemExit("No extended VL53L0X MSP reply. Check the drone IP and its firmware image.")
    if valid_samples < 2:
        raise SystemExit("Firmware replied but did not report at least two distinct valid range samples.")
    print(f"{stop_reason}. Received {valid_samples} distinct valid range samples.")


if __name__ == "__main__":
    main()
