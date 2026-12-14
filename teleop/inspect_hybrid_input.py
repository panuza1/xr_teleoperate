#!/usr/bin/env python3
"""Inspect Quest body/controller events and locomotion input without DDS."""

import argparse
import importlib.metadata
import sys
import time
import json
import math
import socket
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "televuer" / "src"))
sys.path.append(str(Path(__file__).resolve().parent.parent))

from televuer import BODY_JOINT_INDEX, TeleVuerWrapper
from teleop.utils.controller_locomotion import controller_input_fresh, controller_velocity
import vuer


def main():
    parser = argparse.ArgumentParser(description="Inspect Quest input; no DDS or robot commands.")
    parser.add_argument("--frequency", type=float, default=10.0)
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds to run; zero runs until Ctrl-C.")
    parser.add_argument("--input-mode", choices=("controller", "hybrid", "body-controller"), default="body-controller")
    parser.add_argument("--locomotion-input", choices=("quest", "unitree", "none"), default="quest")
    parser.add_argument("--debug-xr-events", action="store_true", help="Log Vuer client lifecycle and raw XR event metadata.")
    parser.add_argument("--glove-port", type=int, help="Optional VRTRIX glove UDP port to listen on.")
    args = parser.parse_args()

    glove_socket = None
    glove_values = None
    glove_updated_at = None
    if args.glove_port is not None:
        if not 1 <= args.glove_port <= 65535:
            parser.error("--glove-port must be between 1 and 65535")
        glove_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        glove_socket.bind(("0.0.0.0", args.glove_port))
        glove_socket.setblocking(False)

    print(f"Input mode: {args.input_mode.upper()} | Locomotion source: {args.locomotion_input.upper()}", flush=True)
    if args.debug_xr_events:
        print(f"Vuer: {importlib.metadata.version('vuer')} at {vuer.__file__}", flush=True)
    if args.locomotion_input != "quest":
        print("Quest locomotion commands: disabled (read-only/no DDS inspection)", flush=True)

    tv = TeleVuerWrapper(
        use_hand_tracking=args.input_mode == "hybrid",
        use_body_tracking=args.input_mode == "body-controller",
        use_controller_input=True,
        img_shape=(480, 1280),
        display_mode="pass-through",
        debug_xr_events=args.debug_xr_events,
    )
    print("NO DDS: open https://<HOST-IP>:8012 and enter VR", flush=True)
    started = time.monotonic()
    try:
        while not args.duration or time.monotonic() - started < args.duration:
            data = tv.get_tele_data()
            now = time.monotonic()
            if glove_socket is not None:
                while True:
                    try:
                        packet, _ = glove_socket.recvfrom(65535)
                    except BlockingIOError:
                        break
                    try:
                        sample = json.loads(packet)
                        fingers = {name: sample[name] for name in ("thumb", "index", "middle", "ring", "pinky")}
                        if sample.get("hand") not in ("left", "right") or not isinstance(sample.get("timestamp"), (int, float)) or isinstance(sample.get("timestamp"), bool) or not math.isfinite(sample["timestamp"]):
                            continue
                        if any(not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value) for value in fingers.values()):
                            continue
                    except (ValueError, TypeError, KeyError, UnicodeDecodeError):
                        continue
                    glove_values = (sample["hand"], fingers)
                    glove_updated_at = now
            body_age = now - data.body_data_updated_at if data.body_data_updated_at else float("inf")
            left_age = now - data.left_controller_data_updated_at if data.left_controller_data_updated_at else float("inf")
            right_age = now - data.right_controller_data_updated_at if data.right_controller_data_updated_at else float("inf")
            vx, vy, vyaw = controller_velocity(data, now) if args.locomotion_input == "quest" else (0.0, 0.0, 0.0)
            poses = data.body_poses
            xyz = lambda name: poses[BODY_JOINT_INDEX[name]][:3, 3].round(3) if poses is not None else "waiting"
            print(
                f"BODY TRACKING: {'active' if 0.0 <= body_age < 0.5 else 'stale'} ({body_age:.3f}s) | "
                f"LEFT SHOULDER XYZ: {xyz('left-shoulder')} | LEFT ELBOW XYZ: {xyz('left-arm-lower')} | "
                f"LEFT WRIST XYZ: {xyz('left-hand-wrist-twist')} | "
                f"RIGHT SHOULDER XYZ: {xyz('right-shoulder')} | RIGHT ELBOW XYZ: {xyz('right-arm-lower')} | "
                f"RIGHT WRIST XYZ: {xyz('right-hand-wrist-twist')} | "
                f"LEFT CONTROLLER: {'active' if controller_input_fresh(data, now, 'left') else 'stale'} ({left_age:.3f}s) | "
                f"RIGHT CONTROLLER: {'active' if controller_input_fresh(data, now, 'right') else 'stale'} ({right_age:.3f}s) | "
                f"LEFT JOYSTICK: {data.left_ctrl_thumbstickValue} | RIGHT JOYSTICK: {data.right_ctrl_thumbstickValue} | "
                + (f"GLOVE: {'active' if 0.0 <= now - glove_updated_at < 0.5 else 'stale'} "
                   f"({now - glove_updated_at:.3f}s) {glove_values[0]} {glove_values[1]} | " if glove_socket is not None and glove_updated_at is not None else
                   ("GLOVE: stale (waiting) | " if glove_socket is not None else ""))
                + f"Move(vx={vx:+.3f}, vy={vy:+.3f}, vyaw={vyaw:+.3f})",
                flush=True,
            )
            time.sleep(1.0 / args.frequency)
    except KeyboardInterrupt:
        pass
    finally:
        tv.close()
        if glove_socket is not None:
            glove_socket.close()


if __name__ == "__main__":
    main()
