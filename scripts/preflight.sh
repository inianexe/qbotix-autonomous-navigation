#!/usr/bin/env bash
set -euo pipefail
QB_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
QB_INTERFACE=${QB_LIDAR_INTERFACE:-enp3s0}
QB_LIDAR_IP=${QB_LIDAR_IP:-192.168.1.108}
QB_HOST_IP=${QB_LIDAR_HOST_IP:-192.168.1.50}
ip -4 -o addr show dev "$QB_INTERFACE"
if ! ip -4 -o addr show dev "$QB_INTERFACE" | awk '{print $4}' | cut -d/ -f1 | grep -Fxq "$QB_HOST_IP"; then
  echo "Assign $QB_HOST_IP/24 to $QB_INTERFACE before starting the driver. Do not duplicate the AGX address on another host." >&2; exit 1
fi
ping -c 3 -W 1 "$QB_LIDAR_IP"
# ss may hide other users' process details; it still reports bound UDP ports.
if ss -H -lun | awk '{print $4}' | grep -Eq ':(56101|56201|56301|56401|56501)$'; then
  echo 'A required Livox UDP port is already bound. Stop the previous driver before starting another.' >&2; exit 1
fi
if [[ -f "$QB_WORKSPACE/install/setup.bash" ]]; then echo 'Workspace overlay found'; else echo 'Workspace has not been built' >&2; exit 1; fi
printf 'Network preflight passed. Still verify LiDAR power and target ROS graph.\n'
