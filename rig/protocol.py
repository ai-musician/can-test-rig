"""
The joint's CAN messages: building frames and reading them, with the layouts from joint.dbc.

Every frame ends with a checksum over the frame id and the other 7 bytes, so a corrupted frame, or a frame meant for
another joint, is recognized and dropped. Commands also carry a counter that must change every frame, so a stuck
sender (repeating the same frame forever) is recognized too.
"""
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path

import can
import cantools

DBC = cantools.database.load_file(Path(__file__).with_name("joint.dbc"))
_COMMAND = DBC.get_message_by_name("JOINT_CMD")
_STATUS = DBC.get_message_by_name("JOINT_STATUS")
_DEBUG = DBC.get_message_by_name("JOINT_DEBUG")


class Mode(IntEnum):
    DISABLE = 0
    POSITION = 1
    CLEAR_FAULT = 2


class State(IntEnum):
    DISABLED = 0
    ENABLED = 1
    FAULT = 2


class Fault(IntEnum):
    NONE = 0
    COMMAND_TIMEOUT = 1
    OVER_TEMPERATURE = 2


@dataclass(frozen=True)
class Command:
    mode: Mode
    counter: int
    target_position: float
    max_velocity: float


@dataclass(frozen=True)
class Status:
    state: State
    counter: int
    position: float
    velocity: float
    temperature: float
    fault: Fault
    timestamp: float = 0.0           # when it was on the bus, in seconds (time.time() clock)


def command_id(node: int) -> int:
    return 0x200 + node


def status_id(node: int) -> int:
    return 0x280 + node


def debug_id(node: int) -> int:
    return 0x7E0 + node


def checksum(frame_id: int, first7: bytes) -> int:
    """Sum of the frame id's two bytes and data bytes 0-6, inverted. Any single wrong bit changes it."""
    return ((sum(first7) + (frame_id & 0xFF) + (frame_id >> 8)) & 0xFF) ^ 0xFF


def _frame(layout, frame_id: int, signals: dict) -> can.Message:
    data = bytearray(layout.encode(signals | {"checksum": 0}))
    data[7] = checksum(frame_id, data[:7])
    return can.Message(arbitration_id=frame_id, data=data, is_extended_id=False)


def _read(layout, frame: can.Message) -> dict | None:
    """The frame's signals, or None if it isn't a valid frame of this layout."""
    if frame.is_extended_id or frame.is_remote_frame or frame.is_error_frame or len(frame.data) != 8:
        return None
    if frame.data[7] != checksum(frame.arbitration_id, frame.data[:7]):
        return None
    return layout.decode(frame.data, decode_choices=False)


# ---------- host -> joint ----------

def command(node: int, mode: Mode, counter: int, target_position: float = 0.0, max_velocity: float = 0.0) -> can.Message:
    return _frame(_COMMAND, command_id(node), {"mode": int(mode), "counter": counter % 16,
                                               "target_position": target_position, "max_velocity": max_velocity})


def read_command(frame: can.Message) -> Command | None:
    s = _read(_COMMAND, frame)
    if s is None or s["mode"] not in Mode._value2member_map_:
        return None
    return Command(Mode(s["mode"]), s["counter"], s["target_position"], s["max_velocity"])


def debug(node: int, temperature: float | None) -> can.Message:
    """Test only: set the temperature the joint reads (None: back to its real sensor)."""
    return _frame(_DEBUG, debug_id(node), {"override_temperature": int(temperature is not None),
                                           "temperature": 0 if temperature is None else temperature})


def read_debug(frame: can.Message) -> tuple[bool, float] | None:
    s = _read(_DEBUG, frame)
    return None if s is None else (bool(s["override_temperature"]), s["temperature"])


# ---------- joint -> host ----------

def status(node: int, state: State, counter: int, position: float, velocity: float, temperature: float,
           fault: Fault) -> can.Message:
    return _frame(_STATUS, status_id(node), {"state": int(state), "counter": counter % 16, "position": position,
                                             "velocity": velocity, "temperature": temperature, "fault": int(fault)})


def read_status(frame: can.Message) -> Status | None:
    s = _read(_STATUS, frame)
    if s is None:
        return None
    return Status(State(s["state"]), s["counter"], s["position"], s["velocity"], s["temperature"], Fault(s["fault"]),
                  frame.timestamp)
