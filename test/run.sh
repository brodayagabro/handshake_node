#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source env.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89 ROS_LOG_DIR="$PWD/log/test_ros" PYTHONDONTWRITEBYTECODE=1
mkdir -p "$ROS_LOG_DIR"

(
    export PYTHONPATH="$PWD/stage3:$PYTHONPATH" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1
    if [[ -n ${CYCLONEDDS_HOME:-} ]]; then export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib:$LD_LIBRARY_PATH"; fi
    "${HANDSHAKE_PYTHON:-python3}" -B -m unittest discover -v -s test -p 'test_*.py'
)
/usr/bin/python3 -Bu test/ros_smoke.py
