#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
if [ -f /ws/install-symlink/setup.bash ]; then
    source /ws/install-symlink/setup.bash
fi

exec "$@"
