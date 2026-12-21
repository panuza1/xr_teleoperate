#!/usr/bin/env python3
"""Read-only DDS preflight for Unitree G1/H1/H1-2 and Inspire DFX."""

import argparse
from contextlib import ExitStack
import math
import threading
import time

# Keep the documented direct invocation from teleop/ working.
if not __package__:
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from teleop.robot_control.h1_joint_limits import H1_JointArmIndex, h1_measured_arm_limit_error


CONFIG = {
    "G1_23": {"state_type": "hg", "slots": 35, "active": 23,
              "arms": (15, 16, 17, 18, 19, 22, 23, 24, 25, 26)},
    "G1_29": {"state_type": "hg", "slots": 35, "active": 29,
              "arms": tuple(range(15, 29))},
    "H1": {"state_type": "go", "slots": 20, "active": 20,
           "arms": tuple(int(joint) for joint in H1_JointArmIndex)},
    "H1_2": {"state_type": "hg", "slots": 35, "active": 27,
             "arms": tuple(range(13, 27))},
}


class StateMonitor:
    def __init__(self, robot):
        self.robot = robot
        self.lock = threading.Lock()
        self.body = None
        self.hand = None
        self.body_times = []
        self.hand_times = []
        self.body_error = None
        self.hand_error = None
        self.max_lost = None

    def on_body(self, msg):
        now = time.monotonic()
        try:
            motors = list(msg.motor_state)
            expected = CONFIG[self.robot]["slots"]
            active = CONFIG[self.robot]["active"]
            if len(motors) != expected:
                raise ValueError(f"motor slots {len(motors)} != expected {expected}")
            if len(motors) < active:
                raise ValueError(f"active motor slots {len(motors)} < expected {active}")
            # G1_23 has gaps in its motor IDs, including before the right arm.
            if self.robot.startswith("G1") and getattr(msg, "mode_machine", None) is None:
                raise ValueError("missing G1 mode_machine")
            checked = motors if self.robot.startswith("G1") else motors[:active]
            q = [float(m.q) for m in checked]
            dq = [float(m.dq) for m in checked]
            if not all(map(math.isfinite, q + dq)):
                raise ValueError("non-finite body joint position or velocity")
            indices = CONFIG[self.robot]["arms"]
            if max(indices) >= len(motors):
                raise ValueError("arm joint index is outside motor array")
            if self.robot == "H1":
                error = h1_measured_arm_limit_error([q[index] for index in indices])
                if error:
                    raise ValueError(error)
            with self.lock:
                self.body = (q, dq)
                self.body_times.append(now)
        except (AttributeError, TypeError, ValueError, IndexError) as exc:
            with self.lock:
                self.body_error = str(exc)
                self.body_times.append(now)

    def on_hand(self, msg):
        now = time.monotonic()
        try:
            states = list(msg.states)
            if len(states) != 12:
                raise ValueError(f"hand motor count {len(states)} != expected 12")
            q = [float(m.q) for m in states]
            lost = [int(m.lost) for m in states]
            if not all(map(math.isfinite, q)):
                raise ValueError("non-finite Inspire joint position")
            if any(x < 0.0 or x > 1.0 for x in q):
                raise ValueError("Inspire normalized joint position outside [0,1]")
            with self.lock:
                self.hand = (q, lost)
                self.max_lost = max(self.max_lost or 0, max(map(abs, lost)))
                self.hand_times.append(now)
        except (AttributeError, TypeError, ValueError, IndexError) as exc:
            with self.lock:
                self.hand_error = str(exc)
                self.hand_times.append(now)


def _rate(times):
    if len(times) < 2 or times[-1] <= times[0]:
        return 0.0
    return (len(times) - 1) / (times[-1] - times[0])


def run_preflight(robot, interface=None, domain=0, timeout=8.0, sample_seconds=2.0,
                  min_hz=10.0, max_age=0.5):
    """Return (passed, details); this function only creates DDS subscribers."""
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_ as GoState
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorStates_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_ as HgState

    monitor = StateMonitor(robot)
    ChannelFactoryInitialize(domain, networkInterface=interface)
    body_type = GoState if CONFIG[robot]["state_type"] == "go" else HgState
    with ExitStack() as resources:
        body_sub = ChannelSubscriber("rt/lowstate", body_type)
        resources.callback(body_sub.Close)
        body_sub.Init(monitor.on_body, 10)
        hand_sub = ChannelSubscriber("rt/inspire/state", MotorStates_)
        resources.callback(hand_sub.Close)
        hand_sub.Init(monitor.on_hand, 10)

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with monitor.lock:
                if monitor.body_times and monitor.hand_times:
                    break
            time.sleep(0.02)
        sample_deadline = time.monotonic() + sample_seconds
        while time.monotonic() < sample_deadline:
            time.sleep(max(0.0, min(0.02, sample_deadline - time.monotonic())))

        with monitor.lock:
            now = time.monotonic()
            body_times = list(monitor.body_times)
            hand_times = list(monitor.hand_times)
            body_error, hand_error = monitor.body_error, monitor.hand_error
            body_age = now - body_times[-1] if body_times else math.inf
            hand_age = now - hand_times[-1] if hand_times else math.inf
            max_lost = monitor.max_lost
    details = [
        f"body slots: {CONFIG[robot]['slots']} DDS / {CONFIG[robot]['active']} active; arm indices: {CONFIG[robot]['arms']}",
        f"hand slots: 12; normalized command/state range: [0,1]; right-first motor order",
        f"rt/lowstate: {len(body_times)} samples, { _rate(body_times):.1f} Hz, age {body_age:.3f}s",
        f"rt/inspire/state: {len(hand_times)} samples, { _rate(hand_times):.1f} Hz, age {hand_age:.3f}s",
        f"Inspire maximum lost counter: {max_lost}",
    ]
    passed = not body_error and not hand_error and body_age <= max_age and hand_age <= max_age
    passed = passed and _rate(body_times) >= min_hz and _rate(hand_times) >= min_hz and max_lost == 0
    if not body_times:
        details.append("body: no rt/lowstate received")
    if not hand_times:
        details.append("hand: no rt/inspire/state received")
    if body_error:
        details.append(f"body validation: {body_error}")
    if hand_error:
        details.append(f"hand validation: {hand_error}")
    if max_lost:
        details.append("hand validation: one or more Inspire lost counters are nonzero")
    return passed, details


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", required=True, choices=tuple(CONFIG))
    parser.add_argument("--interface", help="DDS network interface; omit for SDK default")
    parser.add_argument("--domain", type=int, default=0, help="DDS domain (real hardware default: 0)")
    parser.add_argument("--timeout", type=float, default=8.0, help="bounded initial discovery timeout")
    parser.add_argument("--sample-seconds", type=float, default=2.0)
    parser.add_argument("--min-hz", type=float, default=10.0)
    parser.add_argument("--max-age", type=float, default=0.5)
    args = parser.parse_args()
    if (not 0 < args.timeout <= 60 or not 0 < args.sample_seconds <= 60
            or args.min_hz <= 0 or args.max_age <= 0):
        parser.error("timeout and sampling duration must be in (0, 60] seconds; rates and age must be positive")
    try:
        passed, details = run_preflight(args.robot, args.interface, args.domain,
                                        args.timeout, args.sample_seconds, args.min_hz, args.max_age)
    except Exception as exc:
        print(f"FAIL: DDS preflight could not initialize: {exc}")
        return 1
    for line in details:
        print(line)
    print("PASS: read-only hardware preflight" if passed else "FAIL: read-only hardware preflight")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

