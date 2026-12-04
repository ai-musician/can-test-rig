"""
The device under test: a simulated joint motor controller (one joint of a robot's arm or leg), on a CAN bus.

What it does, i.e. what the tests check:
  - sends its status every 10 ms: state, position, velocity, temperature, fault
  - starts DISABLED; a POSITION command enables it, but only right after a DISABLE or CLEAR_FAULT
    (so a joint that rebooted mid-motion doesn't start moving just because the host is still sending setpoints)
  - moves toward the target no faster than the commanded max velocity, and never past its soft limits
  - COMMAND_TIMEOUT fault: enabled, but no valid command for 100 ms (the host stopped talking)
  - OVER_TEMPERATURE fault: temperature above 80 C; it can only be cleared once it's back under 70 C
  - a fault stops motion at once and stays until CLEAR_FAULT; commands to move are ignored meanwhile
  - drops frames with a wrong checksum, wrong length, or a repeated counter

Tests talk to it only over the bus, as they would to real hardware: swap this for a real controller on a real
bus and the same tests run. To run one on its own (Linux, after scripts/setup_vcan.sh):

    CAN_INTERFACE=socketcan python -m rig.joint --node 1      # and in another terminal: candump vcan0
"""
import argparse
import threading
import time

from rig import protocol
from rig.bus import open_bus
from rig.protocol import Fault, Mode, State


class JointSimulator:
    PERIOD = 0.010            # s between status frames
    WATCHDOG = 0.100          # s without a valid command before COMMAND_TIMEOUT
    LIMIT = 2.5               # rad: soft limits are -LIMIT..+LIMIT
    MOTOR_MAX_VELOCITY = 5.0  # rad/s, whatever the command asks for
    MAX_TEMPERATURE = 80.0    # C: above this, OVER_TEMPERATURE
    CLEAR_TEMPERATURE = 70.0  # C: an over-temperature fault clears only at or below this
    AMBIENT = 35.0            # C: what the sensor reads, unless a test overrides it

    def __init__(self, node: int = 1, position: float = 0.0, bus_factory=open_bus):
        self.node = node
        self.position = position          # survives a power cycle: an absolute encoder knows where the joint is
        self._bus_factory = bus_factory
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._reset()

    def _reset(self):
        """The state a power-up starts with."""
        self.state = State.DISABLED
        self.fault = Fault.NONE
        self.target = self.position
        self.max_velocity = 0.0
        self.velocity = 0.0
        self.temperature_override: float | None = None
        self.last_mode: Mode | None = None      # the last accepted command's mode
        self.last_counter: int | None = None
        self.last_command_at = 0.0
        self.status_counter = 0
        self.rejected = 0                       # frames dropped as invalid (wrong checksum, length, counter)

    # ---------- running ----------

    def start(self) -> "JointSimulator":
        self._bus = self._bus_factory()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name=f"joint-{self.node}", daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        self._bus.shutdown()

    def power_cycle(self, off_for: float = 0.05):
        """Off, then on again: everything but the position is reset."""
        self.stop()
        time.sleep(off_for)
        self._reset()
        self.start()

    def _run(self):
        next_tick = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            if now < next_tick:                                  # until the next tick: handle what arrives
                frame = self._bus.recv(timeout=next_tick - now)
                if frame is not None:
                    self._handle(frame, time.monotonic())
                continue
            self._step(now)
            self._bus.send(protocol.status(self.node, self.state, self.status_counter, self.position,
                                           self.velocity, self.temperature, self.fault))
            self.status_counter = (self.status_counter + 1) % 16
            next_tick += self.PERIOD
            if next_tick < now:                                  # fell behind (a slow machine): don't send a burst
                next_tick = now + self.PERIOD

    # ---------- behavior ----------

    @property
    def temperature(self) -> float:
        return self.AMBIENT if self.temperature_override is None else self.temperature_override

    def _handle(self, frame, now: float):
        if frame.arbitration_id == protocol.debug_id(self.node):
            debug = protocol.read_debug(frame)
            if debug is not None:
                override, temperature = debug
                self.temperature_override = temperature if override else None
            return
        if frame.arbitration_id != protocol.command_id(self.node):
            return                                               # another device's frame
        command = protocol.read_command(frame)
        if command is None or command.counter == self.last_counter:
            self.rejected += 1
            return
        previous_mode = self.last_mode
        self.last_counter, self.last_mode, self.last_command_at = command.counter, command.mode, now

        if command.mode is Mode.DISABLE:
            if self.state is State.ENABLED:
                self.state, self.target = State.DISABLED, self.position
        elif command.mode is Mode.CLEAR_FAULT:
            if self.state is State.FAULT and not (self.fault is Fault.OVER_TEMPERATURE
                                                  and self.temperature > self.CLEAR_TEMPERATURE):
                self.state, self.fault = State.DISABLED, Fault.NONE
        elif command.mode is Mode.POSITION:
            if self.state is State.DISABLED and previous_mode in (Mode.DISABLE, Mode.CLEAR_FAULT):
                self.state = State.ENABLED
            if self.state is State.ENABLED:
                self.target = max(-self.LIMIT, min(self.LIMIT, command.target_position))
                self.max_velocity = min(command.max_velocity, self.MOTOR_MAX_VELOCITY)

    def _step(self, now: float):
        if self.state is not State.FAULT:
            if self.temperature > self.MAX_TEMPERATURE:
                self._fault(Fault.OVER_TEMPERATURE)
            elif self.state is State.ENABLED and now - self.last_command_at > self.WATCHDOG:
                self._fault(Fault.COMMAND_TIMEOUT)
        if self.state is State.ENABLED:
            step = max(-self.max_velocity * self.PERIOD, min(self.max_velocity * self.PERIOD,
                                                             self.target - self.position))
            self.position += step
            self.velocity = step / self.PERIOD
        else:
            self.velocity = 0.0

    def _fault(self, fault: Fault):
        self.state, self.fault, self.target, self.velocity = State.FAULT, fault, self.position, 0.0


def main():
    parser = argparse.ArgumentParser(description="Run one simulated joint on the bus until Ctrl-C.")
    parser.add_argument("--node", type=int, default=1)
    args = parser.parse_args()
    joint = JointSimulator(args.node).start()
    print(f"joint {args.node} on the bus: status every 10 ms as 0x{protocol.status_id(args.node):03X}. Ctrl-C stops.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        joint.stop()


if __name__ == "__main__":
    main()
