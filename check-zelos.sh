#!/usr/bin/env bash
# Test the selected image offline, without devices, ROS peers or the robot launch.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
image=$(docker compose --profile bench config --images bluespark_bench)
mkdir -p traces
echo "Checking $image"
docker run --rm --pull never --network none \
    --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
    -v "$PWD/src/bluespark_telemetry:/check:ro" -v "$PWD/traces:/traces" \
    -w /check "$image" bash -ec '
        source /opt/ros/jazzy/setup.bash
        python3 -c "import zelos_sdk, pyarrow, rclpy, mavros_msgs"
        test -w /traces
        python3 -m pytest -p no:cacheprovider -q test
    '
