"""Arm positions in controller order (left then right), radians."""
G1_23 = (
    (-3.0892, 2.6704), (-1.5882, 2.2515), (-2.618, 2.618),
    (-1.0472, 2.0944), (-1.972222054, 1.972222054),
    (-3.0892, 2.6704), (-2.2515, 1.5882), (-2.618, 2.618),
    (-1.0472, 2.0944), (-1.972222054, 1.972222054),
)
# Additional wrist pitch and yaw from assets/g1/g1_body29_hand14.urdf
WRIST = ((-1.614429558, 1.614429558),) * 2
LIMITS = {
    "G1_23": G1_23,
    "G1_29": G1_23[:5] + WRIST + G1_23[5:] + WRIST,
    "H1": (
        (-2.87, 2.87), (-0.34, 3.11), (-1.3, 4.45), (-1.25, 2.61),
        (-2.87, 2.87), (-3.11, 0.34), (-4.45, 1.3), (-1.25, 2.61),
    ),
}


def check_arm(robot, values):
    for i, (value, (low, high)) in enumerate(zip(values, LIMITS[robot], strict=True)):
        if not low <= value <= high:
            side = "left" if i < len(values) // 2 else "right"
            joint = ("shoulder pitch", "shoulder roll", "shoulder yaw", "elbow",
                     "wrist roll", "wrist pitch", "wrist yaw")[i % (len(values) // 2)]
            raise ValueError(f"{robot} {side} {joint}: {value} outside [{low}, {high}] rad")
