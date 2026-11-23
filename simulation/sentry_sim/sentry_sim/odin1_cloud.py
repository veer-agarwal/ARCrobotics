"""Repack the Gazebo gpu_lidar cloud into the Odin1 driver's /odin1/cloud_raw point layout.

The real Odin1 driver (firmware 0.13.1) publishes /odin1/cloud_raw points with these fields, in
this order:

    x, y, z      FLOAT32   metres, frame lidar
    intensity    UINT8
    confidence   UINT16    the driver drops points below cloud_raw_confidence_threshold
                           (35 in controls_odin1_nav config/odin1_*.yaml)
    offset_time  FLOAT32   time of the point relative to the header stamp

The field order and types are from the firmware notes. The byte offsets are not: no recorded
real cloud is in these repositories. ODIN1_FIELDS packs the fields with no padding
(point_step 19). Every consumer we know reads fields by name (sensor_msgs_py read_points with
field_names, pcl::fromROSMsg), so a different real padding would not change what they read.

Gazebo's gpu_lidar, through ros_gz_bridge, publishes x, y, z, intensity (FLOAT32) and ring
(UINT16) with padding (point_step 32). The mapping:

    x, y, z      copied unchanged, non-finite (no-return) points included
    intensity    gz intensity is the laser_retro of the visual a ray hits (0 when the world sets
                 none). It is rounded and clipped to 0..255; NaN or a missing field gives 0.
                 The real Odin1's intensity scale is not documented here.
    confidence   CONFIDENCE (1000) for every point, so the driver threshold never drops a point.
    offset_time  0.0 for every point: gpu_lidar renders the whole frame at one instant, so there
                 is nothing to deskew (a device-side deskew of this cloud would be a no-op).

Organized or not: the bridge publishes an organized 240 x 180 cloud with non-finite points for
rays that return nothing, and the simulator has always passed that on. Whether the real driver
publishes an organized cloud is not recorded in these repositories, so pack() keeps the input
organized by default; drop_invalid=True drops non-finite points instead (height 1, is_dense).

Pure numpy, no ROS imports, so test/test_odin1_cloud.py runs anywhere. No per-point Python loop:
a 43,200-point frame is a handful of vectorized copies.
"""
import numpy as np

from sentry_sim import namespacing

# sensor_msgs/PointField datatypes.
INT8, UINT8, INT16, UINT16, INT32, UINT32, FLOAT32, FLOAT64 = range(1, 9)
NUMPY_TYPES = {INT8: np.int8, UINT8: np.uint8, INT16: np.int16, UINT16: np.uint16,
               INT32: np.int32, UINT32: np.uint32, FLOAT32: np.float32, FLOAT64: np.float64}

# (name, offset, datatype) of /odin1/cloud_raw, in the driver's order.
ODIN1_FIELDS = (
    ('x', 0, FLOAT32),
    ('y', 4, FLOAT32),
    ('z', 8, FLOAT32),
    ('intensity', 12, UINT8),
    ('confidence', 13, UINT16),
    ('offset_time', 15, FLOAT32),
)
POINT_STEP = 19
CONFIDENCE = 1000
FRAME_ID = 'lidar'
# config/gazebo_bridge.yaml bridges the gpu_lidar cloud here (simulator-private,
# contract/interfaces.yaml backend_private); the relay publishes CLOUD_TOPIC.
GZ_CLOUD_TOPIC = '/arc/sim/odin1/cloud_gz'
CLOUD_TOPIC = '/odin1/cloud_raw'
RAW_PREFIX = '/arc/raw'

OUTPUT_DTYPE = np.dtype({
    'names': [name for name, _, _ in ODIN1_FIELDS],
    'formats': [np.dtype(NUMPY_TYPES[kind]).newbyteorder('<') for _, _, kind in ODIN1_FIELDS],
    'offsets': [offset for _, offset, _ in ODIN1_FIELDS],
    'itemsize': POINT_STEP,
})


def input_dtype(fields, point_step, is_bigendian=False):
    """Structured dtype for the x, y, z (and intensity, if present) fields of an input cloud.
    `fields` are objects with name, offset, datatype and count (sensor_msgs/PointField)."""
    by_name = {f.name: f for f in fields}
    missing = [n for n in ('x', 'y', 'z') if n not in by_name]
    if missing:
        raise ValueError(f'input cloud has no {", ".join(missing)} field')
    order = '>' if is_bigendian else '<'
    names, formats, offsets = [], [], []
    for name in ('x', 'y', 'z', 'intensity'):
        field = by_name.get(name)
        if field is None:
            continue
        if field.datatype not in NUMPY_TYPES or getattr(field, 'count', 1) != 1:
            raise ValueError(f'unsupported {name} field: datatype {field.datatype}')
        size = np.dtype(NUMPY_TYPES[field.datatype]).itemsize
        if field.offset < 0 or field.offset + size > point_step:
            raise ValueError(f'{name} field at offset {field.offset} is outside point_step {point_step}')
        names.append(name)
        formats.append(np.dtype(NUMPY_TYPES[field.datatype]).newbyteorder(order))
        offsets.append(field.offset)
    return np.dtype({'names': names, 'formats': formats, 'offsets': offsets, 'itemsize': point_step})


def _points(data, dtype, width, height, row_step):
    """The width * height input points as a 1-D structured array (row padding removed)."""
    point_step = dtype.itemsize
    count = width * height
    buffer = np.frombuffer(data, dtype=np.uint8)
    if row_step == width * point_step:
        if len(buffer) < count * point_step:
            raise ValueError(f'cloud data is {len(buffer)} bytes, expected {count * point_step}')
        return buffer[:count * point_step].view(dtype)
    if row_step < width * point_step or len(buffer) < row_step * height:
        raise ValueError('cloud row_step / data length is inconsistent')
    rows = buffer[:row_step * height].reshape(height, row_step)[:, :width * point_step]
    return np.ascontiguousarray(rows).reshape(-1).view(dtype)


def intensity_to_uint8(values):
    """Gazebo float intensity -> Odin1 UINT8: rounded, clipped to 0..255, NaN -> 0."""
    values = np.nan_to_num(np.asarray(values, dtype=np.float64), nan=0.0, posinf=255.0, neginf=0.0)
    return np.clip(np.rint(values), 0, 255).astype(np.uint8)


def pack(data, fields, point_step, width, height, row_step, is_bigendian=False, drop_invalid=False):
    """Repack one input cloud. Returns (bytes, width, height, row_step, is_dense) of the
    /odin1/cloud_raw cloud in ODIN1_FIELDS / POINT_STEP layout."""
    source = _points(data, input_dtype(fields, point_step, is_bigendian), width, height, row_step)
    if drop_invalid:
        finite = (np.isfinite(source['x']) & np.isfinite(source['y']) & np.isfinite(source['z']))
        source = source[finite]
        width, height = len(source), 1
    out = np.zeros(len(source), dtype=OUTPUT_DTYPE)
    for axis in ('x', 'y', 'z'):
        out[axis] = source[axis]
    if 'intensity' in source.dtype.names:
        out['intensity'] = intensity_to_uint8(source['intensity'])
    out['confidence'] = CONFIDENCE
    # offset_time stays 0.0 (np.zeros): one render instant per frame.
    is_dense = bool(drop_invalid) or bool(
        np.isfinite(out['x']).all() and np.isfinite(out['y']).all() and np.isfinite(out['z']).all())
    return out.tobytes(), width, height, width * POINT_STEP, is_dense


def relay_topics(namespace='', raw_sensor_topics=()):
    """(input, output) topics of odin1_cloud_relay.py for one sim.launch.py run. The output moves
    under /arc/raw when the ArcSim fault layer owns /odin1/cloud_raw (raw_sensor_topics), exactly
    as sim.launch.py moves bridged topics, so the fault relay republishes it on the real name."""
    source = namespacing.topic(namespace, GZ_CLOUD_TOPIC)
    output = namespacing.topic(namespace, CLOUD_TOPIC)
    if output in raw_sensor_topics:
        output = RAW_PREFIX + output
    return source, output
