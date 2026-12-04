"""
Faults: what the joint does when something goes wrong. These are the tests that matter most on a robot: a joint that
keeps moving after its host crashed, or that restarts moving after a reboot, can hurt someone.
"""
from rig.protocol import Fault, State


def faulted(fault):
    return lambda s: s.state is State.FAULT and s.fault is fault


def test_joint_stops_within_100_ms_when_the_host_goes_silent(host):
    host.hold(0.3, max_velocity=1.0)
    host.wait_for(lambda s: s.state is State.ENABLED, what="ENABLED")
    host.go_silent()
    fault = host.wait_for(faulted(Fault.COMMAND_TIMEOUT), timeout=1.0, what="COMMAND_TIMEOUT")
    silence = fault.timestamp - host.last_sent_at
    # the watchdog is 100 ms; the fault shows in the next status, so up to one period (10 ms) later, plus jitter
    assert 0.100 <= silence <= 0.140, f"faulted {silence * 1000:.0f} ms after the last command"
    assert fault.velocity == 0


def test_a_slow_but_steady_host_does_not_trip_the_watchdog(make_host, joint):
    """Commands every 60 ms: slower than normal (20 ms), still inside the 100 ms watchdog."""
    host = make_host(1, command_period=0.060)
    host.hold(0.2, max_velocity=1.0)
    host.wait_for(lambda s: s.state is State.ENABLED, what="ENABLED")
    assert all(s.state is State.ENABLED for s in host.collect(0.6))


def test_a_fault_stops_motion_at_once(host):
    host.hold(2.0, max_velocity=1.0)
    host.wait_for(lambda s: s.position > 0.2, timeout=1.0, what="position past 0.2")
    host.set_temperature(90)
    fault = host.wait_for(faulted(Fault.OVER_TEMPERATURE), timeout=0.5, what="OVER_TEMPERATURE")
    after = host.collect(0.2)
    assert fault.velocity == 0
    assert all(s.position == fault.position and s.velocity == 0 for s in after), "moved after the fault"


def test_a_faulted_joint_ignores_commands_to_move(host):
    host.hold(0.0)
    host.wait_for(lambda s: s.state is State.ENABLED, what="ENABLED")
    host.go_silent()
    fault = host.wait_for(faulted(Fault.COMMAND_TIMEOUT), timeout=1.0, what="COMMAND_TIMEOUT")
    host.hold(1.0, max_velocity=2.0)                         # the host is back, and asks to move
    after = host.collect(0.3)
    assert all(s.state is State.FAULT and s.position == fault.position for s in after)


def test_over_temperature_clears_only_after_cooling_down(host):
    host.set_temperature(85)
    host.wait_for(faulted(Fault.OVER_TEMPERATURE), timeout=0.5, what="OVER_TEMPERATURE")

    host.set_temperature(75)                                 # under the 80 C limit, not under the 70 C to clear
    host.clear_fault()
    assert all(s.state is State.FAULT for s in host.collect(0.2)), "cleared while still hot"

    host.set_temperature(65)
    cleared = host.wait_for(lambda s: s.state is State.DISABLED, timeout=0.5, what="DISABLED")
    assert cleared.fault is Fault.NONE


def test_after_clearing_a_fault_the_joint_moves_again(host):
    host.hold(0.0)
    host.wait_for(lambda s: s.state is State.ENABLED, what="ENABLED")
    host.go_silent()
    host.wait_for(faulted(Fault.COMMAND_TIMEOUT), timeout=1.0, what="COMMAND_TIMEOUT")
    host.clear_fault()
    host.wait_for(lambda s: s.state is State.DISABLED, timeout=0.5, what="DISABLED")
    host.hold(0.3, max_velocity=2.0)
    host.wait_for(lambda s: abs(s.position - 0.3) < 0.002, timeout=1.0, what="position 0.3")


def test_after_a_power_cycle_the_joint_waits_instead_of_moving(host, joint):
    """The host keeps sending its setpoint through the reboot: the joint must not just pick it up and move."""
    host.hold(0.4, max_velocity=2.0)
    host.wait_for(lambda s: abs(s.position - 0.4) < 0.002, timeout=1.0, what="position 0.4")
    host.hold(1.5, max_velocity=2.0)                         # a new target: the joint is on its way...
    joint.power_cycle()                                      # ...when it loses power
    back = host.wait_for(lambda s: s.state is State.DISABLED, timeout=1.0, what="DISABLED after the reboot")
    after = host.collect(0.3)
    assert all(s.state is State.DISABLED and s.position == back.position for s in after), \
        "moved after the reboot without being enabled again"
