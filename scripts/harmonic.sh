#!/usr/bin/env bash
# Source after Jazzy. A bridge-only ROS installation can shadow the full
# OSRF Harmonic command with a gz binary that has no "sim" subcommand.
if [[ -x /usr/bin/gz ]]; then
    export PATH="/usr/bin:$PATH"
    unset GZ_CONFIG_PATH
    hash -r
fi
gz sim --versions
