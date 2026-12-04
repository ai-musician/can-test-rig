"""Moving the joint: it goes where it's told, no faster than allowed, and never past its limits."""
import pytest

from rig.protocol import Mode, State


def at(position, tolerance=0.002):
    return lambda s: abs(s.position - position) <= tolerance


def test_moves_to_the_target_and_holds_it(host):
    host.hold(0.5, max_velocity=2.0)
    host.wait_for(at(0.5), timeout=1.0, what="position 0.5")
    held = host.collect(0.2)
    assert all(s.state is State.ENABLED and s.position == pytest.approx(0.5, abs=0.002) for s in held)


def test_moves_no_faster_than_the_commanded_velocity(host):
    host.hold(0.6, max_velocity=1.0)
    statuses = host.collect(0.8)
    assert max(abs(s.velocity) for s in statuses) <= 1.0 + 0.01
    positions = [s.position for s in statuses]
    assert positions == sorted(positions), "moved backwards on the way"
    assert max(positions) <= 0.6 + 0.001, "overshot the target"


def test_motor_limit_caps_a_too_fast_command(host):
    host.hold(2.0, max_velocity=50.0)
    statuses = host.collect(0.3)
    assert max(abs(s.velocity) for s in statuses) == pytest.approx(5.0, abs=0.01)


@pytest.mark.parametrize("target, limit", [(3.0, 2.5), (-9.0, -2.5)])
def test_never_moves_past_the_soft_limit(host, target, limit):
    host.hold(target, max_velocity=5.0)
    host.wait_for(at(limit), timeout=1.5, what=f"position {limit}")
    statuses = host.collect(0.2)
    assert all(abs(s.position) <= 2.5 + 0.001 for s in statuses)


def test_disable_stops_the_joint_where_it_is(host):
    host.hold(2.0, max_velocity=1.0)
    host.wait_for(lambda s: s.position > 0.3, timeout=1.0, what="position past 0.3")
    host.disable()
    stopped = host.wait_for(lambda s: s.state is State.DISABLED, timeout=0.5, what="DISABLED")
    after = host.collect(0.2)
    assert all(s.velocity == 0 and s.position == stopped.position for s in after)


def test_the_first_command_after_power_up_does_not_move_the_joint(host):
    """A POSITION command enables only right after DISABLE: without one, the joint stays put."""
    host.stream(Mode.POSITION, 1.0, max_velocity=1.0)       # setpoints, but no DISABLE first
    statuses = host.collect(0.3)
    assert all(s.state is State.DISABLED and s.position == 0 for s in statuses)
