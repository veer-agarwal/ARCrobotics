"""ROS-independent checks for ground-truth odometry samples; never commands motion."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class OdomSample:
    stamp: float
    frame: str
    child: str
    position: tuple
    quaternion: tuple  # x, y, z, w
    linear: tuple
    angular: tuple


def validate_odometry(samples, mode='any'):
    """Return failures and measurements for a steady, flat-floor motion sample.

    Forward means +body X, sideways means +body Y, turn means +yaw.
    Thresholds detect missing/reversed motion, not controller tracking accuracy.
    """
    if mode not in ('any', 'forward', 'sideways', 'turn', 'stopped'):
        raise ValueError(f'unknown mode: {mode}')
    if len(samples) < 2:
        return ['need at least two odometry samples'], {}
    errors = []
    for s in samples:
        if (s.frame, s.child) != ('odom', 'base_footprint'):
            errors.append('expected odom -> base_footprint message frames')
        values = (s.stamp, *s.position, *s.quaternion, *s.linear, *s.angular)
        if not all(math.isfinite(v) for v in values):
            return ['non-finite odometry pose, twist, or stamp'], {}
        if abs(sum(v*v for v in s.quaternion) - 1.0) > 0.01:
            errors.append('orientation quaternion is not unit length')
    if errors:
        return sorted(set(errors)), {}
    if any(b.stamp <= a.stamp for a, b in zip(samples, samples[1:])):
        return ['odometry timestamps must strictly advance'], {}

    def yaw(s):
        x, y, z, w = s.quaternion
        return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))

    first, last = samples[0], samples[-1]
    heading = yaw(first)
    dx, dy = (last.position[i] - first.position[i] for i in (0, 1))
    body_dx = math.cos(heading)*dx + math.sin(heading)*dy
    body_dy = -math.sin(heading)*dx + math.cos(heading)*dy
    # Sum wrapped increments so crossing +/-pi does not reverse a turn.
    dyaw = sum(math.atan2(math.sin(yaw(b)-yaw(a)), math.cos(yaw(b)-yaw(a)))
               for a, b in zip(samples, samples[1:]))
    vx, vy = (sum(s.linear[i] for s in samples)/len(samples) for i in (0, 1))
    wz = sum(s.angular[2] for s in samples)/len(samples)
    summary = dict(samples=len(samples), duration_s=last.stamp-first.stamp,
                   body_dx_m=body_dx, body_dy_m=body_dy, yaw_change_rad=dyaw,
                   mean_vx_mps=vx, mean_vy_mps=vy, mean_wz_radps=wz)
    if mode != 'any' and summary['duration_s'] < 1.0:
        errors.append('motion checks need at least one simulation second')
    if mode == 'forward' and (body_dx <= 0.03 or vx <= 0.02):
        errors.append('forward requires positive body-X displacement and linear.x')
    if mode == 'sideways' and (body_dy <= 0.03 or vy <= 0.02):
        errors.append('sideways requires positive body-Y displacement and linear.y')
    if mode == 'turn' and (dyaw <= 0.03 or wz <= 0.02):
        errors.append('turn requires positive yaw change and angular.z')
    if mode == 'stopped':
        drift = max(math.dist(s.position, first.position) for s in samples)
        rotation = max(2*math.acos(min(1.0, abs(sum(
            a*b for a, b in zip(s.quaternion, first.quaternion))))) for s in samples)
        if drift > 0.02 or rotation > 0.03:
            errors.append('stopped pose drifts more than 0.02 m or 0.03 rad')
        if any(math.hypot(*s.linear) > 0.02 or math.hypot(*s.angular) > 0.02
               for s in samples):
            errors.append('stopped twist exceeds 0.02 m/s or rad/s')
    return errors, summary


def validate_cloud_layout(msg):
    """Check the PointCloud2 layout without importing ROS message classes."""
    errors = []
    if msg.header.frame_id != 'lidar':
        errors.append('cloud frame must be lidar')
    fields = {f.name: f for f in msg.fields}
    # PointField.FLOAT32 is 7 and occupies four bytes.
    if any(name not in fields or fields[name].datatype != 7
           or fields[name].count != 1 or fields[name].offset < 0
           or fields[name].offset + 4 > msg.point_step for name in ('x', 'y', 'z')):
        errors.append('cloud needs in-bounds scalar FLOAT32 x/y/z fields')
    if msg.width*msg.height == 0 or not msg.data:
        errors.append('empty PointCloud2')
    if msg.row_step < msg.width*msg.point_step or len(msg.data) != msg.row_step*msg.height:
        errors.append('PointCloud2 data/row stride is inconsistent')
    return errors
