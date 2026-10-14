"""The Odin1 lidar ray grid, laid out as Gazebo's gpu_lidar lays it out.

Pure standard library, and it reads only the `odin1.lidar` block of the
committed sentry_params.json, so a run can use it with no controls_odin1_nav
checkout.

Gazebo casts `samples` rays from `min_angle` to `max_angle` inclusive. With
240 samples over 120 degrees the step is 120 / 239 = 0.502 degrees, not the
nominal 0.5, and the outermost rays sit exactly on the field-of-view edge.
An Isaac emitter pattern built from these angles therefore puts every ray
where the Gazebo cloud has one, which is what check_odin1_cloud.py's
field-of-view limits assume.

Azimuth is about +Z of the `lidar` frame, positive toward +Y (left).
Elevation is positive toward +Z (up). Both in radians.
"""
import math


def scan_angles(fov_deg, samples):
    """`samples` angles spanning the field of view, edges included."""
    if samples < 2:
        raise ValueError(f'a scan needs at least 2 samples, got {samples}')
    half = math.radians(fov_deg / 2.0)
    step = 2.0 * half / (samples - 1)
    return [-half + i * step for i in range(samples)]


def ray_angles(lidar):
    """(azimuths, elevations) for the `odin1.lidar` block of sentry_params.json."""
    return (scan_angles(lidar['horizontal_fov_deg'], int(lidar['horizontal_samples'])),
            scan_angles(lidar['vertical_fov_deg'], int(lidar['vertical_samples'])))


def ray_directions(lidar):
    """Unit ray directions in the `lidar` frame, row-major by elevation.

    Row r, column c is elevation r and azimuth c, lowest elevation and
    rightmost azimuth first. That is a grid of height = vertical_samples and
    width = horizontal_samples; whether it matches the point order of
    Gazebo's packed cloud is not checked, and no checker depends on it.
    """
    azimuths, elevations = ray_angles(lidar)
    rays = []
    for el in elevations:
        ce, se = math.cos(el), math.sin(el)
        for az in azimuths:
            rays.append((ce * math.cos(az), ce * math.sin(az), se))
    return rays
