#!/usr/bin/env bash
# Creates vcan0, Linux's virtual CAN bus: a CAN interface with no hardware behind it. Programs use it exactly like
# a real one (can0 on a USB-CAN adapter), and candump/cansend from can-utils work on it. Linux only; needs sudo.
#
#   scripts/setup_vcan.sh
#   CAN_INTERFACE=socketcan python -m pytest
set -euo pipefail

if ! sudo modprobe vcan 2>/dev/null; then
  # Ubuntu's cloud kernels (GitHub's runners too) ship vcan in the "extra" modules package
  sudo apt-get update -qq
  sudo apt-get install -y -qq "linux-modules-extra-$(uname -r)"
  sudo modprobe vcan
fi
ip link show vcan0 > /dev/null 2>&1 || sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
ip -brief link show vcan0
