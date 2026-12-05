# Docker / Airlink Sandbox

Container definition and run scripts for the Pluto 1.2 Swarm Ground Station (`ROS 2 Jazzy` + `Gazebo Harmonic`).

## Files
- [Dockerfile](../Dockerfile): Builds `osrf/ros:jazzy-desktop` with `ros-jazzy-ros-gz`, `cv_bridge`, OpenCV, PyQt5, and all workspace packages (`swarm/`, `control/`, `localization/`, `safety/`, `monitoring/`, `sim/`).
- [entrypoint.sh](entrypoint.sh): Sources ROS 2 Jazzy and `/ws/install-symlink/setup.bash`.
- [run_sandbox.sh](run_sandbox.sh): Builds the image and launches the container with host networking, X11 forwarding, GPU/video passthrough (`/dev/video0`, `/dev/dri`), and `logs/` mounted.

## Usage
The Magis V2 SITL firmware submodule must be checked out before building (it is compiled inside the image):
```bash
git clone --recursive <repository-url>      # or, in an existing clone: git submodule update --init
```

```bash
# Build and launch the Swarm GCS GUI inside the container
./docker/run_sandbox.sh

# Or open an interactive shell in the container
./docker/run_sandbox.sh bash
```

The drone firmware (`firmware/`) is excluded from the image by `.dockerignore`; flash it from the host. If the build's `apt-get update` fails with DNS or `invalid signature` errors, see *Troubleshooting* in the [main README](../README.md#docker--airlink-sandbox).
