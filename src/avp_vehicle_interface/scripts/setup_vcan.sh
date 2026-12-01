#!/usr/bin/env bash
# Create a virtual CAN interface (default: vcan0). Needs sudo. Safe to re-run.
set -euo pipefail

IFACE="${1:-vcan0}"

sudo modprobe vcan
if ! ip link show "$IFACE" &>/dev/null; then
  sudo ip link add dev "$IFACE" type vcan
fi
sudo ip link set up "$IFACE"
echo "$IFACE is up:"
ip -details link show "$IFACE" | head -2
