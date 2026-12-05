#!/usr/bin/env python3
"""
Produce a "factory calibrated" EEPROM image for magis_sitl by running the
firmware's OWN calibration procedures, exactly as a user does on a real Pluto:

  1. MSP_MAG_CALIBRATION (206) while the vehicle is turned in all directions
     for 30 s (the SITL tumbles the simulated vehicle; --tumble-for).
  2. MSP_ACC_CALIBRATION (205) with the vehicle level and still.

The firmware computes magZero/magScale/accZero itself and writes them to its
(emulated) flash. Magis V2 is built with MAG_ENFORCE, so an uncalibrated drone
refuses to arm - on hardware and in SITL alike.

Usage: factory_calibrate.py --sitl <path/to/magis_sitl> --out <file.eeprom>
"""
import argparse
import os
import socket
import struct
import subprocess
import sys
import time

MSP_STATUS, MSP_ACC_CALIBRATION, MSP_MAG_CALIBRATION = 101, 205, 206
FSI_ACC_GYRO_CAL, FSI_MAG_CAL, FSI_OK_TO_ARM = 1 << 0, 1 << 1, 1 << 7


def packet(cmd, payload=b""):
    body = bytes([len(payload), cmd]) + payload
    c = 0
    for b in body:
        c ^= b
    return b"$M<" + body + bytes([c])


def request(sock, cmd, timeout=2.0):
    sock.sendall(packet(cmd))
    buf, end = b"", time.time() + timeout
    while time.time() < end:
        sock.settimeout(max(0.05, end - time.time()))
        try:
            d = sock.recv(1024)
        except socket.timeout:
            break
        if not d:
            break
        buf += d
        i = buf.find(b"$M>")
        while i >= 0 and len(buf) >= i + 6:
            n, c = buf[i + 3], buf[i + 4]
            if len(buf) < i + 6 + n:
                break
            if c == cmd:
                return buf[i + 5:i + 5 + n]
            buf = buf[i + 6 + n:]
            i = buf.find(b"$M>")
    return None


def connect(port, timeout=10.0):
    end = time.time() + timeout
    while time.time() < end:
        try:
            return socket.create_connection(("127.0.0.1", port), timeout=2)
        except OSError:
            time.sleep(0.1)
    raise RuntimeError("could not connect to SITL MSP port")


def flags(sock):
    p = request(sock, MSP_STATUS)
    return struct.unpack_from("<H", p)[0] if p else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sitl", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--port", type=int, default=5799)
    ap.add_argument("--speed", type=float, default=10.0)
    a = ap.parse_args()

    if os.path.exists(a.out):
        os.remove(a.out)
    tumble_s = 40.0
    proc = subprocess.Popen([a.sitl, "--standalone", "--instance", "99", "--msp-port", str(a.port),
                             "--eeprom", a.out, "--tumble-for", str(tumble_s), "--speed", str(a.speed)],
                            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    ok = False
    try:
        s = connect(a.port)
        time.sleep(0.2)
        print(f"before: status flags 0x{flags(s):04x}")
        s.sendall(packet(MSP_MAG_CALIBRATION))
        print("compass calibration started (firmware 30 s window), vehicle tumbling ...")
        time.sleep((tumble_s + 3.0) / a.speed)
        s.sendall(packet(MSP_ACC_CALIBRATION))
        print("accelerometer calibration (vehicle level) ...")
        time.sleep(3.0 / a.speed + 0.5)
        f = flags(s)
        print(f"after:  status flags 0x{f:04x}")
        ok = f is not None and not (f & FSI_MAG_CAL) and not (f & FSI_ACC_GYRO_CAL)
        s.close()
    finally:
        proc.terminate()
        try:
            _, err = proc.communicate(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            _, err = proc.communicate()
    if not ok:
        print("calibration FAILED; SITL log:\n" + (err or ""), file=sys.stderr)
        return 1
    print(f"OK: calibrated EEPROM written to {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
