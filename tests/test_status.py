"""The status frame: is it there, on time, complete, and does the joint start in a safe state."""
import statistics

import pytest

from rig.protocol import Fault, State


def test_joint_powers_up_disabled_with_no_fault(host):
    status = host.latest()
    assert (status.state, status.fault, status.velocity) == (State.DISABLED, Fault.NONE, 0.0)


def test_status_comes_every_10_ms(host):
    statuses = host.collect(1.0)
    gaps = [b.timestamp - a.timestamp for a, b in zip(statuses, statuses[1:])]
    assert 95 <= len(statuses) <= 105, f"{len(statuses)} status frames in 1 s, expected ~100"
    assert statistics.mean(gaps) == pytest.approx(0.010, abs=0.0005)
    # one late frame is jitter; a gap of 2+ periods means the host would miss a status
    assert max(gaps) < 0.020, f"longest gap {max(gaps) * 1000:.1f} ms"


def test_no_status_frame_is_lost(host):
    """The counter goes up by one every frame (0..15, then 0): a jump means a lost frame."""
    statuses = host.collect(0.5)
    jumps = [(a.counter, b.counter) for a, b in zip(statuses, statuses[1:]) if b.counter != (a.counter + 1) % 16]
    assert not jumps, f"counter jumped (lost frames): {jumps}"


def test_status_reports_the_temperature(host):
    assert host.latest().temperature == 35
