#!/bin/bash
# Avvio nodo V3 su Jetson Orin NX
# Prerequisiti: JetPack 6.x, ROS 2 Humble, can0 abilitato via device-tree
#
# Per vcan0 (test SIL):
#   sudo modprobe vcan
#   sudo ip link add dev vcan0 type vcan
#   sudo ip link set up vcan0
#
# Per can0 hardware (Jetson Orin NX native CAN-FD):
#   sudo ip link set can0 type can bitrate 500000 dbitrate 2000000 fd on
#   sudo ip link set up can0

set -e

CAN_IFACE=${1:-vcan0}

source /opt/ros/humble/setup.bash
source /opt/avp_v3/setup.bash

echo "Starting iMOVE V3 vehicle_interface_node on ${CAN_IFACE}"

ros2 run avp_vehicle_interface vehicle_interface_node \
  --ros-args \
  --params-file /opt/avp_v3/share/avp_vehicle_interface/config/params_v3.yaml \
  -p can_interface:="${CAN_IFACE}"
