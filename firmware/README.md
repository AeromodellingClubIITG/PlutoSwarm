# Flight-controller firmware (Primus V5)

This firmware runs on the real drone's **Primus V5** flight controller. It is MagisV2 v3.9.1 with our
user code (`PlutoPilot.cpp`). It turns on the downward **VL53L0X ToF** (`XRanging.initAlt()`) for
laser/baro altitude fusion, and it reports ToF, raw IMU and barometer data over MSP. The ground-station
stack (`control/pluto_rc_interface`) uses these readings for height control.

This folder is not copied into the Docker image (it is listed in `.dockerignore`). Flash the drone from
the host before starting the container.

## Files

| File | Use |
| --- | --- |
| `hex/onedrone_PRIMUS_V5_3.9.1.hex` | **Flash this one.** Latest build (2026-11-29), from `source/` with target `PRIMUS_V5`. |
| `hex/onedrone_PRIMUS_V5_3.9.1_2026-11-28-1315.hex` | Previous known-good build, kept as a fallback. |
| `source/` | Full firmware source (`make TARGET=PRIMUS_V5` rebuilds the HEX). |

| HEX | SHA-256 |
| --- | --- |
| `onedrone_PRIMUS_V5_3.9.1.hex` | `de1adacd93c09bfc9630bbb7c70aee4d9ea8c8d6f71be53cc015a93b2dca3239` |
| `onedrone_PRIMUS_V5_3.9.1_2026-11-28-1315.hex` | `6a1df517e02c3b235ec736206cc38617cc2d2090b687bd831624a5f76f8ee9ab` |

Check a file after copying it: `sha256sum firmware/hex/*.hex`.

## Flashing

**Option A: PlutoIDE (VS Code extension, recommended).** Open `firmware/source` as the project. The target
is `PRIMUS_V5` (already set in `plutoide.ini`). Connect the drone over USB and use **Flash**. To flash the
prebuilt file, select `hex/onedrone_PRIMUS_V5_3.9.1.hex`.

**Option B: command line (Linux, serial bootloader).**

```bash
sudo apt install stm32flash
stm32flash -w firmware/hex/onedrone_PRIMUS_V5_3.9.1.hex -v -g 0x0 -b 115200 /dev/ttyUSB0
```

If the board does not enter the bootloader by itself, run `make TARGET=PRIMUS_V5 flash
SERIAL_DEVICE=/dev/ttyUSB0` from `firmware/source`. It sends the `R` reboot-to-bootloader command first.

## After flashing

1. Power-cycle the drone and connect the ground-station PC to its Wi-Fi.
2. Start a telemetry-only drone manager (it never arms; on the host or inside the container from
   `./docker/run_sandbox.sh bash`):
   ```bash
   ros2 launch pluto_rc_interface altitude_hardware.launch.py drone_id:=0 host:=192.168.4.1 \
     telemetry_only:=true capture:=false window:=false
   ```
3. In a second terminal, run `ros2 topic echo --once /pluto_0/state`. Check that `link_ok` is `true`
   and `battery_pct` is non-zero, and that with the drone lifted by hand `tof_range_m` reports a
   distance (it is NaN when no ToF reading is available).

## Rebuilding from source

```bash
cd firmware/source
make TARGET=PRIMUS_V5           # -> Build/PRIMUS_V5/*.hex  (needs arm-none-eabi-gcc, PlutoIDE installs it)
make TARGET=PRIMUS_V5 memory    # flash / RAM usage
```
