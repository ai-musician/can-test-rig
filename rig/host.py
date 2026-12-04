"""
The test side of the bus: what a robot's main computer does with one joint. It sends the current command every
20 ms (with a fresh counter each time, as the joint requires), and keeps every status frame the joint sends.
"""
import threading
import time
from collections import deque
from collections.abc import Callable

import can

from rig import protocol
from rig.bus import open_bus
from rig.protocol import Mode, Status


class JointClient:
    def __init__(self, node: int = 1, command_period: float = 0.020):
        self.node = node
        self.command_period = command_period
        self.bus = open_bus()
        self.counter = 0
        self.last_sent_at = 0.0                  # time.time() of the last command frame sent
        self._command: tuple | None = None       # (mode, target, max velocity) sent every period; None: silent
        self._statuses: deque[Status] = deque(maxlen=5000)    # the last 50 s
        self._received = 0                                     # statuses received in all
        self._changed = threading.Condition()
        self._stop = threading.Event()
        self._notifier = can.Notifier(self.bus, [self._on_frame])
        self._sender = threading.Thread(target=self._send_loop, name=f"host-{node}", daemon=True)
        self._sender.start()

    def close(self):
        self._stop.set()
        self._sender.join(timeout=2)
        self._notifier.stop()
        self.bus.shutdown()

    # ---------- commands ----------

    def hold(self, position: float, max_velocity: float = 1.0):
        """Move to `position` and hold it. Sends DISABLE first if needed: the joint enables only on that edge."""
        if self._command is None or self._command[0] is not Mode.POSITION:
            self.send_once(Mode.DISABLE)
        self.stream(Mode.POSITION, position, max_velocity)

    def stream(self, mode: Mode, target: float = 0.0, max_velocity: float = 0.0):
        """Send this command every period from now on, exactly as given (hold() adds the DISABLE edge)."""
        self._command = (mode, target, max_velocity)

    def disable(self):
        self._command = (Mode.DISABLE, 0.0, 0.0)

    def clear_fault(self):
        self._command = (Mode.CLEAR_FAULT, 0.0, 0.0)

    def go_silent(self):
        """Stop sending commands, as if the host had crashed."""
        self._command = None

    def send_once(self, mode: Mode, target: float = 0.0, max_velocity: float = 0.0):
        self.send_frame(protocol.command(self.node, mode, self.next_counter(), target, max_velocity))

    def send_frame(self, frame: can.Message):
        """Any frame, valid or not: for tests of what the joint does with bad input."""
        self.bus.send(frame)
        self.last_sent_at = time.time()

    def next_counter(self) -> int:
        self.counter = (self.counter + 1) % 16
        return self.counter

    def set_temperature(self, celsius: float | None):
        """Test only: what the joint's temperature sensor reads (None: back to normal)."""
        self.bus.send(protocol.debug(self.node, celsius))

    def _send_loop(self):
        while not self._stop.wait(self.command_period):
            command = self._command
            if command is not None:
                self.send_once(*command)

    # ---------- status ----------

    def _on_frame(self, frame: can.Message):
        if frame.arbitration_id == protocol.status_id(self.node):
            status = protocol.read_status(frame)
            if status is not None:
                with self._changed:
                    self._statuses.append(status)
                    self._received += 1
                    self._changed.notify_all()

    def latest(self, timeout: float = 1.0) -> Status:
        return self.wait_for(lambda s: True, timeout, "any status")

    def wait_for(self, condition: Callable[[Status], bool], timeout: float = 2.0, what: str = "") -> Status:
        """The first status from now on that meets the condition. Fails with the last status seen."""
        deadline = time.monotonic() + timeout
        with self._changed:
            seen = self._received
            while True:
                new = min(self._received - seen, len(self._statuses))
                for status in list(self._statuses)[len(self._statuses) - new:]:
                    if condition(status):
                        return status
                seen = self._received
                left = deadline - time.monotonic()
                if left <= 0:
                    last = self._statuses[-1] if self._statuses else "no status at all"
                    raise AssertionError(f"joint {self.node}: no status with {what or 'that'} in {timeout} s; "
                                         f"last: {last}")
                self._changed.wait(left)

    def collect(self, seconds: float) -> list[Status]:
        """Every status that arrives in the next `seconds`."""
        start = time.time()
        time.sleep(seconds)
        with self._changed:
            return [s for s in self._statuses if s.timestamp >= start]
