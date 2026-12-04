# can-test-rig

A virtual test rig for a robot joint's motor controller on a CAN bus: a simulated controller (the device under test),
a host that commands it, and PyTest tests that check its timing, motion, safety faults, and handling of bad frames.
It runs on Linux's virtual CAN bus (`vcan0`) in CI, and anywhere else on python-can's built-in virtual bus.

The tests talk to the joint only through CAN frames, as they would to real hardware. Replace the simulator with a
real controller on a real bus (`CAN_INTERFACE=pcan`, `kvaser`, `socketcan` on `can0`...) and the same tests run.

## What's in it

| Part | File | What it is |
|---|---|---|
| **Messages** | [`rig/joint.dbc`](rig/joint.dbc) | The CAN messages, in DBC (the standard format CAN tools read): command, status, a test-only debug frame |
| **Device under test** | [`rig/joint.py`](rig/joint.py) | A simulated joint controller: status every 10 ms, a state machine, motion, a watchdog, faults |
| **Host** | [`rig/host.py`](rig/host.py) | What a robot's main computer does: a command every 20 ms, keeps every status |
| **Frames** | [`rig/protocol.py`](rig/protocol.py) | Building and reading frames with the DBC, plus a checksum and a rolling counter |
| **Bus load** | [`rig/busload.py`](rig/busload.py) | Bits the traffic would take on a real 500 kbit/s bus |
| **Tests** | [`tests/`](tests) | 36 tests, below |

## What the tests check

| File | Checks |
|---|---|
| `test_protocol.py` | The DBC matches the code, values survive encoding, **every single-bit error is caught** by the checksum (all 64 bits) |
| `test_status.py` | Powers up DISABLED; status **every 10 ms** (count, mean period, longest gap); no frame lost (the counter never skips) |
| `test_motion.py` | Reaches and holds a target; never faster than commanded, nor than the motor's limit; never past the soft limits; DISABLE stops it |
| `test_safety.py` | Host goes silent: **fault within 100-140 ms**; a slow (60 ms) host doesn't trip it; a fault stops motion at once; a faulted joint ignores move commands; over-temperature clears only after cooling (hysteresis); **after a power cycle the joint doesn't resume moving** although the host is still sending setpoints |
| `test_robustness.py` | 7 kinds of bad frames are dropped: wrong checksum, too short, repeated counter (stuck sender), extended id, remote frame, another joint's frame, unknown mode |
| `test_bus.py` | Two joints on one bus: a command moves only its own joint; the traffic stays **under 20% of the bus** |

Each test records the bus. When one fails, its recording is kept in `reports/can/<test>.log`, in candump format:

```bash
python -m cantools decode --single-line rig/joint.dbc < reports/can/test_name.log
# (…) rig 281#210A0064004B00A2 R :: JOINT_STATUS(state: ENABLED, counter: 2, position: 0.01 rad, velocity: 1.0 rad/s, …)
```

## Run it

```bash
python3.12 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m pytest                    # ~1 min, on the virtual bus: works on macOS and Linux
```

On Linux, on a real SocketCAN interface:

```bash
scripts/setup_vcan.sh               # creates vcan0 (needs sudo)
CAN_INTERFACE=socketcan python -m pytest

# watch a joint on the bus, like at a test bench (sudo apt install can-utils)
CAN_INTERFACE=socketcan python -m rig.joint --node 1 &
candump vcan0 | python -m cantools decode --single-line rig/joint.dbc
```

CI ([`.github/workflows/tests.yml`](.github/workflows/tests.yml)) runs the tests on Ubuntu twice, on `vcan0` and on
the virtual bus, shows a few decoded frames from `candump` in the log, and uploads the bus recordings of failed tests.
The timing tests need a machine that keeps a 10 ms loop: GitHub's macOS VMs don't (42 of 100 status frames a second),
so they aren't used; a real Mac is fine.

## The joint's rules (the spec the tests check)

- Status (`0x280 + node`) every 10 ms: state, position, velocity, temperature, fault, a counter 0-15, a checksum.
- Commands (`0x200 + node`) every 20 ms from the host. Each has a new counter and a checksum over the id and data;
  a frame with a wrong checksum, wrong length or a repeated counter is dropped.
- It starts DISABLED. A POSITION command enables it **only right after a DISABLE or CLEAR_FAULT**: a joint that
  rebooted mid-motion stays still even though the host is still sending setpoints.
- It moves toward the target at the commanded max velocity (at most 5 rad/s), within -2.5..+2.5 rad.
- Faults stop motion at once and stay until CLEAR_FAULT:
  - COMMAND_TIMEOUT: enabled, and no valid command for 100 ms.
  - OVER_TEMPERATURE: above 80 C. It can be cleared only at or below 70 C.

## What a simulation can't tell you

- **Real timing.** This is Python on a normal OS: the status period is ~10 ms with sub-millisecond jitter, good
  enough to test the host's side. A real controller's timing has to be measured on the real one, with hardware
  timestamps.
- **The physical bus.** `vcan0` has no bit rate, no electrical errors, no arbitration delays, no bus-off. Bus load
  is computed (worst-case bit stuffing), not measured.
- **The real firmware.** The simulator is what the tests run against until there's hardware; the point is that the
  same tests then run against the hardware.

## What I'd add next

- A hardware-in-the-loop run: the same tests against a real motor controller through a USB-CAN adapter.
- Bus faults: error frames, a node going bus-off and recovering, a babbling node that floods the bus.
- CAN FD frames (64 bytes), and a fuller protocol such as CANopen (CiA 402 drive state machine).
- Long soak runs, tracking the timing (period and jitter) over hours, not one second.
