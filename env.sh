#!/usr/bin/env bash
# Source in each Bash terminal. This script never starts a node.
_handshake_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash || return 1
if [[ -f "$_handshake_root/install/local_setup.bash" ]]; then
    source "$_handshake_root/install/local_setup.bash" || return 1
fi
# An explicitly selected ROS workspace takes precedence over bundled interfaces.
if [[ -n ${NEUROHUMANOID_WS:-} ]]; then
    source "$NEUROHUMANOID_WS/install/local_setup.bash" || return 1
fi
if [[ -z ${HANDSHAKE_PYTHON:-} ]]; then
    if [[ -x "$_handshake_root/.venv/bin/python" ]]; then
        export HANDSHAKE_PYTHON="$_handshake_root/.venv/bin/python"
    elif [[ -x "$HOME/miniconda3/envs/g1_arm_control/bin/python" ]]; then
        export HANDSHAKE_PYTHON="$HOME/miniconda3/envs/g1_arm_control/bin/python"
    else
        export HANDSHAKE_PYTHON=/usr/bin/python3
    fi
fi
# Retain compatibility with the original G1 environment. The Linux x86_64
# Python wheel includes its own library and needs no separate DDS checkout.
if [[ -z ${CYCLONEDDS_HOME:-} && -d "$_handshake_root/../cyclonedds/install/lib" ]]; then
    export CYCLONEDDS_HOME="$(cd "$_handshake_root/../cyclonedds/install" && pwd)"
fi
unset _handshake_root
