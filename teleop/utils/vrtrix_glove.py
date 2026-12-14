"""Small UDP receiver and packet validation for VRTRIX normalized bends."""

import json
import math
import socket
import time

FINGER_NAMES = ("thumb", "index", "middle", "ring", "pinky")
# Match the existing DFX controller's initialized normalized command (fully open).
SAFE_SIM_THUMB_ROTATION = 1.0


def parse_glove_packet(packet):
    """Return (hand, bends) for a valid VRTRIX packet, otherwise None."""
    try:
        sample = json.loads(packet)
        hand = sample["hand"]
        timestamp = sample["timestamp"]
        bends = {name: sample[name] for name in FINGER_NAMES}
        if hand not in ("left", "right"):
            return None
        if (not isinstance(timestamp, (int, float)) or isinstance(timestamp, bool)
                or not math.isfinite(timestamp)):
            return None
        if any(not isinstance(value, (int, float)) or isinstance(value, bool)
               or not math.isfinite(value) or not 0.0 <= value <= 1.0
               for value in bends.values()):
            return None
        return hand, bends
    except (ValueError, TypeError, KeyError, UnicodeDecodeError):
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


def glove_sample_fresh(updated_at, now=None, timeout=0.5):
    now = time.monotonic() if now is None else now
    return updated_at is not None and 0.0 <= now - updated_at < timeout


def glove_command_allowed(authorized, hand_code, updated_at, now=None):
    return bool(authorized and hand_code in (1, 2) and glove_sample_fresh(updated_at, now))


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


def open_glove_socket(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    sock.setblocking(False)
    return sock
