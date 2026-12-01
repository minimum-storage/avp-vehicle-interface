#!/usr/bin/env bash
# One-time setup on Ubuntu 24.04 + ROS 2 Jazzy. Needs sudo.
set -euo pipefail

sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-autoware-control-msgs \
  ros-jazzy-autoware-vehicle-msgs \
  can-utils

bash "$(dirname "$0")/src/avp_vehicle_interface/scripts/setup_vcan.sh" vcan0
