"""
Which CAN bus to use. Every part of the rig opens its own connection to the same bus, like separate devices on a
real one.

    CAN_INTERFACE=socketcan CAN_CHANNEL=vcan0   Linux's virtual CAN bus (scripts/setup_vcan.sh); what CI uses.
                                                candump vcan0 shows every frame, as on real hardware.
    (default) virtual                           python-can's in-process bus: works anywhere, including macOS.
"""
import os

import can

INTERFACE = os.getenv("CAN_INTERFACE", "virtual")
CHANNEL = os.getenv("CAN_CHANNEL", "vcan0" if INTERFACE == "socketcan" else "rig")
BITRATE = 500_000      # bits/s of the real bus this rig stands in for; vcan itself has no speed (see busload.py)


def open_bus() -> can.BusABC:
    return can.Bus(interface=INTERFACE, channel=CHANNEL)
