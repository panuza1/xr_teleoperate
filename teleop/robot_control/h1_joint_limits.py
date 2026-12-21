from enum import IntEnum


class H1_JointArmIndex(IntEnum):
    # Arm arrays are left first, while H1 DDS motor slots are right first.
    kLeftShoulderPitch = 16
    kLeftShoulderRoll = 17
    kLeftShoulderYaw = 18
    kLeftElbow = 19
    kRightShoulderPitch = 12
    kRightShoulderRoll = 13
    kRightShoulderYaw = 14
    kRightElbow = 15


# Unitree H1 URDF, in the same left-first order as H1_JointArmIndex.
H1_ARM_POSITION_LIMITS = (
    (-2.87, 2.87), (-0.34, 3.11), (-1.3, 4.45), (-1.25, 2.61),
    (-2.87, 2.87), (-3.11, 0.34), (-4.45, 1.3), (-1.25, 2.61),
)


def h1_measured_arm_limit_error(arm_q):
    """Report all out-of-range positions from a finite, left-first arm sample."""
    violations = []
    for joint, q, (lower, upper) in zip(H1_JointArmIndex, arm_q, H1_ARM_POSITION_LIMITS):
        if q < lower:
            violations.append(
                f"{joint.name} (DDS {joint.value}) measured {float(q)!r} rad below lower limit {lower:.2f} rad"
            )
        elif q > upper:
            violations.append(
                f"{joint.name} (DDS {joint.value}) measured {float(q)!r} rad above upper limit {upper:.2f} rad"
            )
    if violations:
        return "H1 measured arm joint-limit violation: " + ", ".join(violations)
    return None
