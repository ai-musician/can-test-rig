"""Several joints on one bus: they don't hear each other's commands, and the traffic fits the bus."""
import time

from rig import busload
from rig.bus import BITRATE, open_bus
from rig.protocol import State


def test_a_command_moves_only_the_joint_it_is_for(host, make_joint, make_host):
    make_joint(2)
    host2 = make_host(2)
    host.hold(0.5, max_velocity=2.0)
    host.wait_for(lambda s: abs(s.position - 0.5) < 0.002, timeout=1.0, what="joint 1 at 0.5")
    joint2 = host2.collect(0.3)
    assert len(joint2) >= 25, "joint 2 stopped reporting"
    assert all(s.state is State.DISABLED and s.position == 0 for s in joint2), "joint 2 moved"


def test_two_joints_use_under_20_percent_of_the_bus(host, make_joint, make_host):
    make_joint(2)
    make_host(2).hold(-0.5)
    host.hold(0.5)
    listener = open_bus()
    try:
        frames, start = [], time.monotonic()
        while time.monotonic() - start < 1.0:
            frame = listener.recv(timeout=0.1)
            if frame is not None:
                frames.append(frame)
    finally:
        listener.shutdown()
    load = busload.load(frames, 1.0)
    per_joint = load / 2
    print(f"\n{len(frames)} frames/s, {load:.1%} of a {BITRATE // 1000} kbit/s bus; "
          f"~{int(0.5 / per_joint)} joints would fit under 50%")
    assert 280 <= len(frames) <= 320, "expected ~300 frames/s: 2 x (100 status + 50 commands)"
    assert load < 0.20
