"""The message layouts and the checksum, without a bus: fast checks that run before anything talks."""
import pytest

from rig import protocol
from rig.protocol import Fault, Mode, State


def test_dbc_matches_the_ids_the_code_uses():
    assert protocol.DBC.get_message_by_name("JOINT_CMD").frame_id == protocol.command_id(1)
    assert protocol.DBC.get_message_by_name("JOINT_STATUS").frame_id == protocol.status_id(1)
    assert protocol.DBC.get_message_by_name("JOINT_DEBUG").frame_id == protocol.debug_id(1)
    assert all(m.length == 8 for m in protocol.DBC.messages)


@pytest.mark.parametrize("target, velocity", [(0.0, 0.0), (1.234, 2.5), (-2.5, 5.0), (32.767, 655.35)])
def test_command_survives_the_round_trip(target, velocity):
    frame = protocol.command(3, Mode.POSITION, 7, target, velocity)
    assert frame.arbitration_id == 0x203
    assert protocol.read_command(frame) == protocol.Command(Mode.POSITION, 7, target, velocity)


def test_status_survives_the_round_trip():
    frame = protocol.status(1, State.FAULT, 15, -1.5, -0.25, 85, Fault.OVER_TEMPERATURE)
    status = protocol.read_status(frame)
    assert (status.state, status.counter, status.position, status.velocity, status.temperature, status.fault) == \
        (State.FAULT, 15, -1.5, -0.25, 85, Fault.OVER_TEMPERATURE)


def test_values_are_rounded_to_the_signal_resolution():
    """Position has 1 mrad resolution: what the joint reads is what fits in the frame."""
    frame = protocol.command(1, Mode.POSITION, 1, 0.12345, 1.0)
    assert protocol.read_command(frame).target_position == pytest.approx(0.123, abs=1e-9)


def test_every_single_bit_error_is_detected():
    """Flip each of the 64 bits in turn: the checksum must catch every one."""
    frame = protocol.command(1, Mode.POSITION, 5, 1.0, 2.0)
    for bit in range(64):
        corrupted = bytearray(frame.data)
        corrupted[bit // 8] ^= 1 << (bit % 8)
        bad = frame.__class__(arbitration_id=frame.arbitration_id, data=corrupted, is_extended_id=False)
        assert protocol.read_command(bad) is None, f"bit {bit} flipped, frame still accepted"


def test_a_frame_for_another_joint_fails_its_checksum():
    """The checksum covers the id: node 2's frame, sent with node 1's id, isn't valid for node 1."""
    frame = protocol.command(2, Mode.POSITION, 5, 1.0, 2.0)
    frame.arbitration_id = protocol.command_id(1)
    assert protocol.read_command(frame) is None
