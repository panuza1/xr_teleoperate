"""Visual behavior cloning for fixed-workcell Inspire demonstrations."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

from .arm_limits import LIMITS, check_arm


def visual(rgb):
    image = rgb.convert("RGB").resize((12, 8), Image.Resampling.BILINEAR)
    return np.asarray(image, dtype=float).flatten() / 255


def validate(robot, vector):
    n = len(LIMITS[robot])
    if vector.shape != (n + 12,) or not np.isfinite(vector).all():
        raise ValueError("invalid state/action dimensions or non-finite values")
    check_arm(robot, vector[:n])
    if np.any((vector[n:] < 0) | (vector[n:] > 1)):
        raise ValueError("Inspire target outside [0,1]")


def joints(robot, group):
    dof = len(LIMITS[robot]) // 2
    parts = []
    for key, size in zip(("left_arm", "right_arm", "left_ee", "right_ee"), (dof, dof, 6, 6)):
        part = np.asarray(group[key]["qpos"], dtype=float)
        if part.shape != (size,):
            raise ValueError(f"invalid {key} size")
        parts.append(part)
    vector = np.concatenate(parts)
    validate(robot, vector)
    return vector


def phase(progress):
    # Time features distinguish reaching, closing and lifting at similar poses.
    return np.exp(-((np.linspace(0, 1, 12) - progress) / .1)**2)


def episode(path, robot):
    record = json.loads((path / "data.json").read_text())
    info = record["info"]
    if info["robot"] != robot or info["source"] != "real-vrtrix-inspire":
        raise ValueError(f"{path}: robot or source mismatch")
    if record["failed_frames"] or len(record["data"]) < 2:
        raise ValueError(f"{path}: incomplete recording")
    obs, actions = [], []
    start = record["data"][0]["observation_timestamp"]
    duration = record["data"][-1]["observation_timestamp"] - start
    if not 0 < duration <= 10:
        raise ValueError("demonstrate one pick within 10 seconds")
    previous = -1
    for i, frame in enumerate(record["data"]):
        t = frame["observation_timestamp"]
        a = frame["action_timestamp"]
        if (frame["idx"] != i or frame["tracking_valid"] is not True
                or not 0 <= t <= a <= frame["frame_timestamp"] or not 0 <= a-t < .2
                or not np.isfinite(frame["frame_timestamp"]) or t <= previous
                or (i and t-previous > .2)):
            raise ValueError(f"{path} frame {i}: invalid tracking or timing")
        previous = t
        image = (path / frame["colors"]["color_0"]).resolve()
        if not image.is_relative_to(path.resolve()):
            raise ValueError("image outside episode")
        with Image.open(image) as rgb:
            obs.append(np.r_[joints(robot, frame["states"]), visual(rgb), phase((t-start)/duration)])
        actions.append(joints(robot, frame["actions"]))
    return np.stack(obs), np.stack(actions), duration, info["right_ring_disabled"]


def fit(x, y):
    # Ridge regression on action residuals. The measured pose is the hold baseline.
    center = x.mean(axis=0)
    design = x - center
    delta = y - x[:, :y.shape[1]]
    bias = delta.mean(axis=0)
    weights = np.linalg.solve(design.T @ design + np.eye(x.shape[1]), design.T @ (delta-bias))
    return dict(center=center, weights=weights, bias=bias, low=x.min(0), high=x.max(0))


def predict(model, x):
    return x[..., :len(model["bias"])] + (x-model["center"]) @ model["weights"] + model["bias"]


def train(robot, paths, output):
    if len(paths) < 2 or len(set(p.resolve() for p in paths)) != len(paths):
        raise ValueError("select distinct successful demonstrations; last one is held out")
    data = [episode(p, robot) for p in paths]
    test, truth, _, disabled = data.pop()
    if any(d[3] != disabled for d in data):
        raise ValueError("mixed ring configurations")
    duration = float(np.median([d[2] for d in data]))
    if any(np.array_equal(test, obs) for obs, *_ in data):
        raise ValueError("duplicate held-out trajectory")
    x, y = (np.concatenate(part) for part in zip(*(d[:2] for d in data)))
    model = fit(x, y)
    model["start_pose"] = np.median([d[0][0, :y.shape[1]] for d in data], axis=0)
    pred = predict(model, test)
    n = len(LIMITS[robot])
    metrics = {}
    for name, s in (("arm_rad", slice(0, n)), ("hand", slice(n, n+12))):
        metrics[name] = float(np.abs(pred[:, s]-truth[:, s]).mean())
        metrics["hold_"+name] = float(np.abs(test[:, s]-truth[:, s]).mean())
    with output.open("xb") as f:
        np.savez(f, robot=robot, duration=duration, disabled=disabled, metrics=json.dumps(metrics), **model)
    return metrics


def load_policy(path, robot, ring_disabled=False):
    with np.load(path, allow_pickle=False) as data:
        if str(data["robot"]) != robot:
            raise ValueError("policy robot mismatch")
        model = {key: data[key] for key in ("center", "weights", "bias", "low", "high", "start_pose")}
        duration = float(data["duration"])
        if bool(data["disabled"]) != ring_disabled or not 0 < duration <= 10:
            raise ValueError("incompatible ring setting or duration")
    n = len(LIMITS[robot]) + 12
    for key, arr in model.items():
        shape = {"start_pose": (n,), "bias": (n,), "weights": (n+300, n)}.get(key, (n+300,))
        if arr.shape != shape or not np.isfinite(arr).all():
            raise ValueError(f"invalid checkpoint {key}")
    model["duration"] = duration
    return model


def target(model, robot, state, rgb, progress):
    return guarded_target(model, robot, state, visual(rgb), progress)


def guarded_target(model, robot, state, pixels, progress):
    validate(robot, state)
    if progress < .1 and np.max(np.abs(model["start_pose"]-state)) > .1:
        raise ValueError("start pose differs from demonstrations")
    x = np.r_[state, pixels, phase(progress)]
    n = len(LIMITS[robot])
    if np.any((state < model["low"][:len(state)]-.1) | (state > model["high"][:len(state)]+.1)):
        raise ValueError("pose outside demonstrations")
    if np.mean(np.abs(x[len(state):-12]-model["center"][len(state):-12])) > .15:
        raise ValueError("scene outside demonstrations")
    action = predict(model, x)
    validate(robot, action)
    if np.max(abs(action[:n]-state[:n])) > .15 or np.max(abs(action[n:]-state[n:])) > .25:
        raise ValueError("excessive proposed action")
    # Bound the measured-to-command step. Keep unobserved thumb opposition unchanged.
    delta = np.clip(action-state, -.02, .02)
    delta[[-1, -7]] = 0
    return state + delta


def run_policy(model, robot, camera, binocular, arm, hands, stopped, seconds, ring_disabled):
    """Run inside an authorized hardware session, with no XR or glove input."""
    import time
    start = time.monotonic()
    last_image = None
    last_change = start
    seconds = min(seconds, model["duration"])
    sent = False
    while not stopped() and time.monotonic()-start < seconds:
        tick = time.monotonic()
        frame = camera.get_head_frame()
        if frame is None or frame.bgr is None:
            raise RuntimeError("missing head camera")
        bgr = frame.bgr
        if binocular:
            bgr = bgr[:, :bgr.shape[1]//2]
        if np.array_equal(bgr, last_image):
            if tick-last_change >= .2:
                raise RuntimeError("frozen head camera")
            time.sleep(.005)
            continue
        first = last_image is None
        last_image = bgr.copy()
        if first:
            # Require an updated frame after start before sending anything.
            continue
        if tick-last_change >= .2:
            raise RuntimeError("camera or control loop stalled")
        last_change = tick
        with hands._state_lock:
            hand_time = hands._state_updated_at
            lost = hands._state_lost
            hand_q = hands.left_hand_state_array[:] + hands.right_hand_state_array[:]
        current = np.r_[arm.get_current_dual_arm_q(), hand_q]
        cmd = target(model, robot, current, Image.fromarray(last_image[:, :, ::-1]),
                     (tick-start)/model["duration"])
        if ring_disabled:
            cmd[-5] = current[-5]
        now = time.monotonic()
        if stopped() or now-start >= seconds:
            break
        if (arm._stop_event.is_set() or hands._stop_event.is_set()
                or not arm.publish_thread.is_alive() or not arm.subscribe_thread.is_alive()
                or not hands.hand_control_worker.is_alive() or not arm._fresh_valid_state(.2)
                or not 0 <= now-hand_time < .2 or not lost or any(lost) or now-tick >= .1):
            raise RuntimeError("policy feedback unavailable or stale")
        if not sent and np.max(np.abs(model["start_pose"]-current)) > .1:
            raise ValueError("initial pose differs from demonstrations")
        sent = True
        arm.ctrl_dual_arm(cmd[:-12], np.zeros_like(cmd[:-12]))
        if not stopped():
            hands.ctrl_dual_hand(cmd[-12:-6], cmd[-6:])
        time.sleep(max(0, 1/30 - (time.monotonic()-tick)))

    if not sent and not stopped():
        raise RuntimeError("no fresh camera frames during policy window")


def preview(path, robot, checkpoint):
    x, truth, _, disabled = episode(path, robot)
    model = load_policy(checkpoint, robot, disabled)
    size = truth.shape[1]
    frames = json.loads((path / "data.json").read_text())["data"]
    start = frames[0]["observation_timestamp"]
    for frame, row, desired in zip(frames, x, truth):
        elapsed = frame["observation_timestamp"] - start
        if elapsed > model["duration"]:
            break
        q = row[:size]
        action = guarded_target(model, robot, q, row[size:-12], elapsed/model["duration"])
        if disabled:
            action[-5] = q[-5]
        yield dict(seconds=elapsed, measured=q.tolist(), predicted=action.tolist(),
                   demonstrated=desired.tolist())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", choices=LIMITS)
    parser.add_argument("successful", nargs="+", type=Path, help="last episode is validation only")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--output", type=Path)
    mode.add_argument("--preview", type=Path, help="checkpoint for offline evaluation of one episode")
    args = parser.parse_args()
    if args.preview:
        if len(args.successful) != 1:
            parser.error("preview takes exactly one episode")
        for row in preview(args.successful[0], args.robot, args.preview):
            print(json.dumps(row))
    else:
        print(json.dumps(train(args.robot, args.successful, args.output), indent=2))
