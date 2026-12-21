#!/usr/bin/env bash
# Source in bash before building or running this ROS 2 overlay.
_handshake_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash || return 1
source "${NEUROHUMANOID_WS:-$_handshake_root/../neurohumanoid_ROS}/install/local_setup.bash" || return 1
if [[ -f "$_handshake_root/install/local_setup.bash" ]]; then
    source "$_handshake_root/install/local_setup.bash" || return 1
fi
if [[ -z ${HANDSHAKE_PYTHON:-} && -x "$HOME/miniconda3/envs/g1_arm_control/bin/python" ]]; then
    export HANDSHAKE_PYTHON="$HOME/miniconda3/envs/g1_arm_control/bin/python"
fi
if [[ -z ${CYCLONEDDS_HOME:-} && -d "$_handshake_root/../cyclonedds/install/lib" ]]; then
    export CYCLONEDDS_HOME="$(cd "$_handshake_root/../cyclonedds/install" && pwd)"
fi
unset _handshake_root
