"""Small UDP receiver and packet validation for VRTRIX normalized bends."""

import json
import math
import socket
import time

FINGER_NAMES = ("thumb", "index", "middle", "ring", "pinky")
MAX_GLOVE_PACKETS_PER_POLL = 128
# Match the existing DFX controller's initialized normalized command (fully open).
SAFE_SIM_THUMB_ROTATION = 1.0


def parse_glove_packet(packet):
    """Return (hand, bends) for a valid VRTRIX packet, otherwise None."""
    try:
        sample = json.loads(packet)
        hand = sample["hand"]
        timestamp = sample["timestamp"]
        disabled = sample.get("disabled_fingers", [])
        if hand not in ("left", "right"):
            return None
        if (not isinstance(disabled, list)
                or any(name not in FINGER_NAMES for name in disabled)
                or len(disabled) != len(set(disabled))
                or (hand != "right" and disabled)):
            return None
        disabled = set(disabled)
        present = {name for name in FINGER_NAMES if name in sample}
        if present != set(FINGER_NAMES) - disabled:
            return None
        bends = {name: sample[name] for name in present}
        if (not isinstance(timestamp, (int, float)) or isinstance(timestamp, bool)
                or not math.isfinite(timestamp)):
            return None
        if any(not isinstance(value, (int, float)) or isinstance(value, bool)
               or not math.isfinite(value) or not 0.0 <= value <= 1.0
               for value in bends.values()):
            return None
        return hand, bends
    except (ValueError, TypeError, KeyError, OverflowError):
        return None


def receive_latest_glove_sample(sock, updated_at=None, sample=None, now=None):
    """Drain a nonblocking UDP socket and return the newest valid sample state."""
    now = time.monotonic() if now is None else now
    while True:
        try:
            packet, _ = sock.recvfrom(65535)
        except BlockingIOError:
            break
        parsed = parse_glove_packet(packet)
        if parsed is not None:
            sample, updated_at = parsed, now
    return sample, updated_at


def receive_latest_glove_samples(sock, samples=None, updated_at=None):
    """Read a bounded batch of UDP packets and update independent clocks per hand."""
    samples = {} if samples is None else dict(samples)
    updated_at = {} if updated_at is None else dict(updated_at)
    for _ in range(MAX_GLOVE_PACKETS_PER_POLL):
        try:
            packet, _ = sock.recvfrom(65535)
        except BlockingIOError:
            break
        parsed = parse_glove_packet(packet)
        if parsed is None:
            continue
        hand, bends = parsed
        samples[hand] = bends
        updated_at[hand] = time.monotonic()
    return samples, updated_at


def update_glove_inputs(sock, samples, received_at, hand_arrays, finger_valid, updated_at,
                        disable_right_ring):
    latest, latest_times = receive_latest_glove_samples(sock, samples, received_at)
    with updated_at.get_lock():
        for index, hand in enumerate(("left", "right")):
            if latest_times.get(hand) == received_at.get(hand):
                continue
            bends = controlled_glove_bends(hand, latest[hand], disable_right_ring)
            expected = set(FINGER_NAMES)
            if disable_right_ring and hand == "right":
                expected.remove("ring")
            if bends.keys() != expected:
                continue
            with hand_arrays[index].get_lock():
                hand_arrays[index][:] = [bends.get(name, 0.0) for name in FINGER_NAMES]
            with finger_valid.get_lock():
                finger_valid[index * 5:index * 5 + 5] = [name in bends for name in FINGER_NAMES]
            updated_at[index] = latest_times[hand]
    return latest, latest_times


def glove_sample_fresh(updated_at, now=None, timeout=0.5):
    now = time.monotonic() if now is None else now
    return updated_at is not None and updated_at > 0.0 and 0.0 <= now - updated_at < timeout


def glove_command_allowed(authorized, hand_code, updated_at, now=None):
    return bool(authorized and hand_code in (1, 2) and glove_sample_fresh(updated_at, now))


def controlled_glove_bends(hand, bends, disable_right_ring=False):
    """Drop a configured faulty right ring measurement before shared storage."""
    if hand not in ("left", "right"):
        raise ValueError("hand must be left or right")
    if disable_right_ring and hand == "right":
        return {name: value for name, value in bends.items() if name != "ring"}
    return dict(bends)


def vrtrix_bends_to_inspire_dfx(bends, thumb_rotation=SAFE_SIM_THUMB_ROTATION):
    """Map VRTRIX thumb/index/middle/ring/pinky bends to DFX motor order.

    DFX normalized angle is 1=open and 0=closed. Thumb rotation is fixed.
    Output order: pinky, ring, middle, index, thumb bend, thumb rotation.
    """
    return [1.0 - bends[name] for name in ("pinky", "ring", "middle", "index", "thumb")] + [thumb_rotation]


def update_active_hand_targets(left_target, right_target, hand_code, bends):
    """Return updated L/R targets while preserving the inactive hand."""
    target = vrtrix_bends_to_inspire_dfx(bends)
    if hand_code == 1:
        return target, list(right_target)
    if hand_code == 2:
        return list(left_target), target
    raise ValueError("hand_code must be 1 (left) or 2 (right)")


def update_inspire_hand_target(current_target, bends, disabled_fingers=()):
    """Update one DFX hand target without inventing omitted measurements.

    A finger listed as disabled is commanded fully open. Other absent finger
    samples retain their previous target. DFX order is pinky, ring, middle,
    index, thumb bend, thumb rotation.
    """
    if len(current_target) != 6:
        raise ValueError("Inspire hand target must have six motors")
    disabled = set(disabled_fingers)
    if not disabled.issubset(FINGER_NAMES):
        raise ValueError("Unknown disabled finger")
    target = list(current_target)
    for motor, name in enumerate(("pinky", "ring", "middle", "index", "thumb")):
        # An explicitly disabled sensor always wins, even if an older or
        # full-width sender still includes its value in the packet.
        if name in disabled:
            target[motor] = 1.0
        elif name in bends:
            target[motor] = 1.0 - bends[name]
    target[5] = SAFE_SIM_THUMB_ROTATION
    return target


def open_glove_socket(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("0.0.0.0", port))
        sock.setblocking(False)
        return sock
    except BaseException:
        sock.close()
        raise
