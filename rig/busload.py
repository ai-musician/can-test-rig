"""
Bus load: how much of a real bus's capacity the traffic would use.

vcan has no speed (frames go through as fast as the computer can copy them), so the rig counts the frames and
computes the bits they would take on a real 500 kbit/s bus. For an 11-bit id frame with n data bytes that is
47 + 8n bits, plus up to (34 + 8n - 1) // 4 stuff bits (a bit the controller inserts after 5 equal bits).
The worst case is used, so the result is an upper bound.
"""
import can

from rig.bus import BITRATE


def frame_bits(frame: can.Message) -> int:
    n = len(frame.data)
    return 47 + 8 * n + (34 + 8 * n - 1) // 4


def load(frames: list[can.Message], seconds: float, bitrate: int = BITRATE) -> float:
    """Fraction (0..1) of the bus the frames would use over `seconds`."""
    return sum(frame_bits(f) for f in frames) / (bitrate * seconds)
