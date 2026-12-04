"""
Bad frames: noise, a buggy sender, a stuck sender, a frame meant for someone else. The joint must drop each one
and keep doing what the last valid command said.
"""
import time

import can
import pytest

from rig import protocol
from rig.protocol import Mode, State

NODE = 1


def frame(target=2.0, counter=1, node=NODE) -> can.Message:
    return protocol.command(node, Mode.POSITION, counter, target, max_velocity=5.0)


def wrong_checksum(counter):
    f = frame(counter=counter)
    f.data[7] ^= 0xFF
    return f


def too_short(counter):
    f = frame(counter=counter)
    return can.Message(arbitration_id=f.arbitration_id, data=f.data[:7], is_extended_id=False)


def repeated_counter(counter):
    return frame(counter=counter)                # called with the counter of the valid frame just before it


def extended_id(counter):
    f = frame(counter=counter)
    return can.Message(arbitration_id=f.arbitration_id, data=f.data, is_extended_id=True)


def remote_frame(counter):
    return can.Message(arbitration_id=protocol.command_id(NODE), is_remote_frame=True, dlc=8, is_extended_id=False)


def another_joints_frame(counter):
    f = frame(counter=counter, node=2)
    f.arbitration_id = protocol.command_id(NODE)
    return f


def unknown_mode(counter):
    f = frame(counter=counter)
    f.data[0] = (f.data[0] & 0xF0) | 7           # mode 7 doesn't exist; the checksum is made valid again
    f.data[7] = protocol.checksum(f.arbitration_id, f.data[:7])
    return f


BAD_FRAMES = [wrong_checksum, too_short, repeated_counter, extended_id, remote_frame, another_joints_frame,
              unknown_mode]


@pytest.mark.parametrize("bad_frame", BAD_FRAMES, ids=lambda f: f.__name__)
def test_bad_frames_are_dropped(host, joint, bad_frame):
    """Every 5 ms, a valid "hold 0" then a bad "go to 2.0, fast". If one bad frame got through, the joint would move."""
    host.hold(0.0)
    host.wait_for(lambda s: s.state is State.ENABLED, what="ENABLED")
    host.go_silent()                                     # from here on, this test sends every frame itself
    rejected_before = joint.rejected
    sent = 0
    end = time.monotonic() + 0.2
    while time.monotonic() < end:
        counter = host.next_counter()
        host.send_frame(protocol.command(NODE, Mode.POSITION, counter, 0.0, 5.0))
        host.send_frame(bad_frame(host.next_counter() if bad_frame is not repeated_counter else counter))
        sent += 1
        time.sleep(0.005)
    statuses = host.collect(0.05)
    assert all(s.state is State.ENABLED and abs(s.position) < 0.002 for s in statuses), \
        f"the joint moved or faulted: {sorted({(s.state.name, s.fault.name, s.position) for s in statuses})}"
    # the simulator also counts what it dropped (a real controller would report this as a diagnostic counter)
    if bad_frame not in (extended_id, remote_frame):     # those aren't the joint's frames at all: ignored, not counted
        assert joint.rejected - rejected_before == sent
