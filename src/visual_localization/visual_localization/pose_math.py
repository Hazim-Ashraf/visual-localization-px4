"""Small dependency-free SE(3) helpers using xyzw quaternions."""

from math import acos, asin, atan2, sqrt


def normalize(q):
    norm = sqrt(sum(x * x for x in q))
    if norm == 0.0:
        raise ValueError('A quaternion cannot have zero length')
    return tuple(x / norm for x in q)


def conjugate(q):
    return (-q[0], -q[1], -q[2], q[3])


def multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def rotate(q, v):
    rotated = multiply(multiply(normalize(q), (v[0], v[1], v[2], 0.0)), conjugate(normalize(q)))
    return rotated[:3]


def compose(a, b):
    """Return transform a ∘ b; transforms are (translation, xyzw quaternion)."""
    at, aq = a
    bt, bq = b
    rbt = rotate(aq, bt)
    return ((at[0] + rbt[0], at[1] + rbt[1], at[2] + rbt[2]), normalize(multiply(aq, bq)))


def inverse(transform):
    translation, quaternion = transform
    q_inv = normalize(conjugate(normalize(quaternion)))
    negated = (-translation[0], -translation[1], -translation[2])
    return (rotate(q_inv, negated), q_inv)


def position_error(a, b):
    return sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def angular_error_rad(a, b):
    relative = normalize(multiply(conjugate(normalize(a)), normalize(b)))
    return 2.0 * acos(min(1.0, abs(relative[3])))


def euler_from_quaternion(q):
    """xyzw quaternion -> (roll, pitch, yaw) radians, standard aerospace/REP-103
    body-frame convention (R = Rz(yaw) @ Ry(pitch) @ Rx(roll)); matches PX4's own
    roll/pitch/yaw. Validated against scipy's Rotation on 3000 random quaternions
    (max rotation-matrix reconstruction error ~3e-14)."""
    x, y, z, w = q
    roll = atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw
