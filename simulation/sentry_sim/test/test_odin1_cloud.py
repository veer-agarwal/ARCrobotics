"""The Odin1 /odin1/cloud_raw repacking (sentry_sim/odin1_cloud.py), without ROS or Gazebo.

    python3 -m pytest test/test_odin1_cloud.py
"""
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
from sentry_sim import odin1_cloud  # noqa: E402
from sentry_sim.odin1_cloud import (  # noqa: E402
    CONFIDENCE, FLOAT32, ODIN1_FIELDS, OUTPUT_DTYPE, POINT_STEP, UINT16, UINT8, intensity_to_uint8,
    pack, relay_topics)

# The layout ros_gz_bridge gives a gz.msgs.PointCloudPacked from gpu_lidar.
GZ_FIELDS = [NS(name='x', offset=0, datatype=FLOAT32, count=1),
             NS(name='y', offset=4, datatype=FLOAT32, count=1),
             NS(name='z', offset=8, datatype=FLOAT32, count=1),
             NS(name='intensity', offset=16, datatype=FLOAT32, count=1),
             NS(name='ring', offset=20, datatype=UINT16, count=1)]
GZ_STEP = 32
GZ_DTYPE = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'ring'],
                     'formats': ['<f4', '<f4', '<f4', '<f4', '<u2'],
                     'offsets': [0, 4, 8, 16, 20], 'itemsize': GZ_STEP})


def gz_cloud(xyz, intensity=None, width=None, height=1):
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    points = np.zeros(len(xyz), dtype=GZ_DTYPE)
    points['x'], points['y'], points['z'] = xyz.T
    points['intensity'] = 0.0 if intensity is None else intensity
    points['ring'] = np.arange(len(xyz)) % 7
    width = width or len(xyz) // height
    return points.tobytes(), width, height


def unpack(data):
    return np.frombuffer(data, dtype=OUTPUT_DTYPE)


def test_layout_is_the_driver_order_and_types():
    assert [(n, k) for n, _, k in ODIN1_FIELDS] == [
        ('x', FLOAT32), ('y', FLOAT32), ('z', FLOAT32), ('intensity', UINT8),
        ('confidence', UINT16), ('offset_time', FLOAT32)]
    sizes = {FLOAT32: 4, UINT8: 1, UINT16: 2}
    end = 0
    for _, offset, kind in ODIN1_FIELDS:   # in order, no overlap, no padding
        assert offset == end
        end = offset + sizes[kind]
    assert end == POINT_STEP == OUTPUT_DTYPE.itemsize == 19


def test_xyz_copied_and_constant_fields_set():
    xyz = [[1.0, 2.0, 3.0], [-4.5, 0.25, 7.0]]
    data, width, height = gz_cloud(xyz, intensity=[12.4, 300.0])
    out, w, h, row_step, dense = pack(data, GZ_FIELDS, GZ_STEP, width, height, width * GZ_STEP)
    points = unpack(out)
    assert (w, h, row_step, dense) == (2, 1, 2 * POINT_STEP, True)
    assert len(out) == 2 * POINT_STEP
    np.testing.assert_array_equal(np.column_stack([points['x'], points['y'], points['z']]),
                                  np.asarray(xyz, dtype=np.float32))
    assert points['intensity'].tolist() == [12, 255]
    assert (points['confidence'] == CONFIDENCE).all()
    assert (points['offset_time'] == 0.0).all()


def test_intensity_mapping_rounds_clips_and_zeroes_nan():
    values = [-3.0, 0.4, 0.6, 254.6, 1e6, np.nan, np.inf, -np.inf]
    assert intensity_to_uint8(values).tolist() == [0, 0, 1, 255, 255, 0, 255, 0]


def test_organized_cloud_with_no_returns_is_kept_by_default():
    inf = np.inf
    xyz = [[1, 0, 0], [inf, inf, inf], [0, 1, 0], [np.nan, np.nan, np.nan], [0, 0, 1], [2, 2, 2]]
    data, width, height = gz_cloud(xyz, height=2)
    out, w, h, row_step, dense = pack(data, GZ_FIELDS, GZ_STEP, width, height, width * GZ_STEP)
    assert (w, h, row_step, dense) == (3, 2, 3 * POINT_STEP, False)
    points = unpack(out)
    assert np.isinf(points['x'][1]) and np.isnan(points['x'][3])
    assert (points['confidence'] == CONFIDENCE).all()


def test_drop_invalid_gives_a_dense_unorganized_cloud():
    xyz = [[1, 0, 0], [np.inf, np.inf, np.inf], [0, 1, 0], [np.nan, 0, 0]]
    data, width, height = gz_cloud(xyz, height=2)
    out, w, h, row_step, dense = pack(data, GZ_FIELDS, GZ_STEP, width, height, width * GZ_STEP,
                                      drop_invalid=True)
    assert (w, h, row_step, dense) == (2, 1, 2 * POINT_STEP, True)
    assert unpack(out)['y'].tolist() == [0.0, 1.0]


def test_row_padding_is_removed():
    data, width, height = gz_cloud([[1, 2, 3], [4, 5, 6], [7, 8, 9], [10, 11, 12]], height=2)
    padded = b''.join(data[r * 2 * GZ_STEP:(r + 1) * 2 * GZ_STEP] + b'\xff' * 8 for r in range(2))
    out, w, h, _, _ = pack(padded, GZ_FIELDS, GZ_STEP, width, height, 2 * GZ_STEP + 8)
    assert (w, h) == (2, 2)
    assert unpack(out)['x'].tolist() == [1, 4, 7, 10]


def test_cloud_without_intensity_gets_zero_intensity():
    xyz_only = GZ_FIELDS[:3]
    data = np.array([[1, 2, 3]], dtype='<f4').tobytes()
    out, *_ = pack(data, xyz_only, 12, 1, 1, 12)
    assert unpack(out)['intensity'].tolist() == [0]


def test_big_endian_input():
    fields = GZ_FIELDS[:3]
    data = np.array([[1.5, -2.0, 3.25]], dtype='>f4').tobytes()
    out, *_ = pack(data, fields, 12, 1, 1, 12, is_bigendian=True)
    assert unpack(out)['y'].tolist() == [-2.0]


@pytest.mark.parametrize('change', ['missing_z', 'outside', 'short'])
def test_malformed_input_is_refused(change):
    fields = list(GZ_FIELDS)
    data, width, height = gz_cloud([[1, 2, 3], [4, 5, 6]])
    if change == 'missing_z':
        fields = [f for f in fields if f.name != 'z']
    elif change == 'outside':
        fields[0] = NS(name='x', offset=30, datatype=FLOAT32, count=1)
    else:
        data = data[:-1]
    with pytest.raises(ValueError):
        pack(data, fields, GZ_STEP, width, height, width * GZ_STEP)


def test_full_frame_is_fast_enough_for_10_hz():
    """240 x 180 organized frame, the Odin1 model's full size. Generous bound for a slow CPU."""
    import time
    rng = np.random.default_rng(0)
    xyz = rng.uniform(-30, 30, size=(240 * 180, 3))
    xyz[::5] = np.inf
    data, width, height = gz_cloud(xyz, intensity=rng.uniform(0, 300, len(xyz)), height=180)
    start = time.perf_counter()
    for _ in range(10):
        out, w, h, _, _ = pack(data, GZ_FIELDS, GZ_STEP, width, height, width * GZ_STEP)
    per_frame = (time.perf_counter() - start) / 10
    assert (w, h) == (240, 180) and len(out) == 240 * 180 * POINT_STEP
    assert per_frame < 0.05, f'{per_frame * 1e3:.1f} ms per frame'


def test_relay_topics_follow_namespace_and_fault_layer():
    assert relay_topics() == ('/arc/sim/odin1/cloud_gz', '/odin1/cloud_raw')
    assert relay_topics('', ['/odin1/cloud_raw', '/odin1/imu']) == (
        '/arc/sim/odin1/cloud_gz', '/arc/raw/odin1/cloud_raw')
    assert relay_topics('red_sentry') == (
        '/red_sentry/arc/sim/odin1/cloud_gz', '/red_sentry/odin1/cloud_raw')


def test_bridge_publishes_the_gz_cloud_where_the_relay_reads_it():
    with open(PKG / 'config' / 'gazebo_bridge.yaml', encoding='utf-8') as f:
        entries = {e['ros_topic_name']: e for e in yaml.safe_load(f)}
    assert odin1_cloud.CLOUD_TOPIC not in entries     # only the relay publishes /odin1/cloud_raw
    entry = entries[odin1_cloud.GZ_CLOUD_TOPIC]
    assert (entry['gz_topic_name'], entry['ros_type_name'], entry['direction']) == (
        '/odin1/lidar/points', 'sensor_msgs/msg/PointCloud2', 'GZ_TO_ROS')


def test_relay_script_defaults_match_the_module():
    source = (PKG / 'scripts' / 'odin1_cloud_relay.py').read_text(encoding='utf-8')
    assert f"'input_topic', '{odin1_cloud.GZ_CLOUD_TOPIC}'" in source
    assert f"'output_topic', '{odin1_cloud.CLOUD_TOPIC}'" in source
    launch = (PKG / 'launch' / 'sim.launch.py').read_text(encoding='utf-8')
    assert "executable='odin1_cloud_relay.py'" in launch
    assert 'odin1_cloud.relay_topics(ns, raw_topics)' in launch
