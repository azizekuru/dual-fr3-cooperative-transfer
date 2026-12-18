"""Candidate homogeneous rigid-body properties; not measured material/grasp parameters."""
import math
from .objects import validate_object


def properties(spec, mass_kg=0.05, friction=1.0):
    validate_object(spec)
    if (type(mass_kg) not in (int, float) or not math.isfinite(mass_kg) or mass_kg <= 0 or
            type(friction) not in (int, float) or not math.isfinite(friction) or friction < 0):
        raise ValueError('Kütle pozitif, sürtünme negatif olmayan sonlu bir sayı olmalı.')
    x, y, z = spec['dimensions_m'];m = mass_kg
    if spec['shape'] == 'cylinder':
        r = x / 2
        ixx = iyy = m * (3 * r * r + z * z) / 12
        izz = m * r * r / 2
    else:
        ixx, iyy, izz = m * (y*y + z*z) / 12, m * (x*x + z*z) / 12, m * (x*x + y*y) / 12
    return {'mass_kg': m, 'friction': friction, 'inertia_kg_m2': [ixx, iyy, izz]}


def pose_metrics(spec, pose, expected_xy, support_z):
    x, y, z, qx, qy, qz, qw = pose
    if not all(math.isfinite(v) for v in pose):
        raise ValueError('Sonlu olmayan konum ölçümü.')
    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if abs(norm - 1) > 0.01:
        raise ValueError('Geçersiz yönelim ölçümü.')
    qx, qy, qz, qw = (v / norm for v in (qx, qy, qz, qw))
    # Last row of R: projection of object axes onto world Z.
    rx, ry, rz = 2*(qx*qz - qw*qy), 2*(qy*qz + qw*qx), 1 - 2*(qx*qx + qy*qy)
    dx, dy, dz = spec['dimensions_m']
    if spec['shape'] == 'cylinder':
        extent = dx / 2 * math.sqrt(max(0, 1 - rz*rz)) + dz / 2 * abs(rz)
    else:
        extent = (abs(rx)*dx + abs(ry)*dy + abs(rz)*dz) / 2
    return {'xy_error_mm': 1000*math.hypot(x-expected_xy[0], y-expected_xy[1]),
            'bottom_gap_mm': 1000*(z-extent-support_z),
            'tilt_deg': math.degrees(math.acos(max(-1, min(1, rz))))}
