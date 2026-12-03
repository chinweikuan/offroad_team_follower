#!/usr/bin/env bash
# Smoke test for the development image. CI runs it inside the container on every pull
# request; run it by hand the same way:
#
#   source /opt/ros/jazzy/setup.bash
#   scripts/smoke_test.sh
#
# Checks, in order:
#   1. PyTorch imports from the virtual environment at /opt/ml.
#   2. The system Python still has the setuptools that colcon needs. Installing PyTorch
#      into the system Python would upgrade it (see docs/verification/ml_toolchain.md).
#   3. A small world simulates one minute headless, with the camera subscribed through
#      ros_gz_bridge, without a stall (scripts/soak_test.sh).

set -eu

repo=$(cd "$(dirname "$0")/.." && pwd)
out=$(mktemp -d)

echo "== PyTorch in /opt/ml"
/opt/ml/bin/python -c "import torch; print('torch', torch.__version__)"

echo "== setuptools in the system Python"
version=$(python3 -c "import setuptools; print(setuptools.__version__)")
echo "setuptools $version"
case $version in
    68.*) ;;
    *) echo "expected setuptools 68.x, the Ubuntu 24.04 version"; exit 1 ;;
esac

echo "== Gazebo with a subscribed camera, 1 sim minute"
if ! "$repo/scripts/soak_test.sh" "$repo/tests/smoke/sensor_smoke.sdf" 1 "$out/smoke.csv" \
        --subscribe "/camera@sensor_msgs/msg/Image[gz.msgs.Image" \
        --check-topic /camera \
        --max-wall-minutes 5; then
    echo "-- samples"; cat "$out/smoke.csv"
    echo "-- gz sim log"; tail -50 "$out/smoke.csv.gz.log"
    echo "-- bridge log"; tail -20 "$out/smoke.csv.bridge.log"
    exit 1
fi

echo "smoke test passed"
