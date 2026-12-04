"""
Fixtures: the joint under test, the host that commands it, and a recording of the bus for every test.

The recording is what an engineer reads first when a test fails, like a candump from a test bench: it's kept in
reports/can/<test>.log (candump format) for failed tests, and deleted for passed ones.
"""
from pathlib import Path

import can
import pytest

from rig.bus import open_bus
from rig.host import JointClient
from rig.joint import JointSimulator

RECORDINGS = Path(__file__).resolve().parents[1] / "reports/can"


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    """Keeps each phase's result on the test, so the recorder knows in teardown whether the test failed."""
    outcome = yield
    report = outcome.get_result()
    setattr(item, f"report_{report.when}", report)


@pytest.fixture(autouse=True)
def bus_recording(request):
    """Every frame on the bus during the test. Started first, so it sees the joint's first frame."""
    RECORDINGS.mkdir(parents=True, exist_ok=True)
    path = RECORDINGS / f"{request.node.name}.log".replace("/", "_")
    bus = open_bus()
    logger = can.Logger(str(path))
    notifier = can.Notifier(bus, [logger])
    yield path
    notifier.stop()
    logger.stop()
    bus.shutdown()
    failed = any(getattr(request.node, f"report_{when}", None) and getattr(request.node, f"report_{when}").failed
                 for when in ("setup", "call"))
    if not failed:
        path.unlink(missing_ok=True)


@pytest.fixture
def make_joint():
    """Starts simulated joints (each is a separate device on the bus), and stops them after the test."""
    joints = []

    def make(node: int = 1, **kwargs) -> JointSimulator:
        joints.append(JointSimulator(node, **kwargs).start())
        return joints[-1]
    yield make
    for joint in joints:
        joint.stop()


@pytest.fixture
def make_host():
    """Hosts that command one joint each."""
    hosts = []

    def make(node: int = 1, **kwargs) -> JointClient:
        hosts.append(JointClient(node, **kwargs))
        return hosts[-1]
    yield make
    for host in hosts:
        host.close()


@pytest.fixture
def joint(make_joint) -> JointSimulator:
    """Joint 1, just powered on: DISABLED at position 0."""
    return make_joint(1)


@pytest.fixture
def host(make_host, joint) -> JointClient:
    """The host side for joint 1, once the joint is talking."""
    client = make_host(1)
    client.latest()
    return client
