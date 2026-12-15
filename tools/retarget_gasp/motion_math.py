"""Right-handed Z-up math shared by source importers and motion feature extraction."""
import math
from typing import Tuple

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]  # (x, y, z, w)


def v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def q_rot(q: Quat, v: Vec3) -> Vec3:
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def q_yaw_z(angle_rad: float) -> Quat:
    """Right-handed rotation around +Z: rotates +Y toward -X for positive angle,
    matching standard RH Z-up quaternions. Starfield heading = atan2(fwd.x, fwd.y)
    corresponds to Z-angle = -heading."""
    h = angle_rad * 0.5
    return (0.0, 0.0, math.sin(h), math.cos(h))


def wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi
