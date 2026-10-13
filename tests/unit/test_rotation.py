"""Fixed-axis RPY. The multi-axis cases are the ones a wrong composition order
gets wrong; the single-axis case passes either way and so proves nothing."""
import math
import unittest

from arc_isaac.rotation import quat_to_matrix, quat_to_rpy, rpy_to_quat


def _mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
                 for i in range(3))


def _reference(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll), built from the three matrices."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = ((1, 0, 0), (0, cr, -sr), (0, sr, cr))
    ry = ((cp, 0, sp), (0, 1, 0), (-sp, 0, cp))
    rz = ((cy, -sy, 0), (sy, cy, 0), (0, 0, 1))
    return _mul(rz, _mul(ry, rx))


def _apply(m, v):
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


class Rotation(unittest.TestCase):
    def assertMatrixEqual(self, a, b):
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(a[i][j], b[i][j], places=12)

    def test_matches_the_matrix_product(self):
        cases = [(0, 0, 0), (0, -0.25933, 0), (0.3, -0.7, 1.9),
                 (-math.pi / 2, 0, math.pi / 2), (-math.pi / 2, 0, -math.pi / 2),
                 (-0.0324, -0.0092, 0.0223)]
        for rpy in cases:
            with self.subTest(rpy=rpy):
                self.assertMatrixEqual(quat_to_matrix(rpy_to_quat(*rpy)), _reference(*rpy))

    def test_order_matters_for_multi_axis(self):
        # The reversed order is the Gf.Rotation trap; it must differ here.
        rpy = (-math.pi / 2, 0, math.pi / 2)
        cr, sr = math.cos(rpy[0]), math.sin(rpy[0])
        cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
        wrong = _mul(((1, 0, 0), (0, cr, -sr), (0, sr, cr)),
                     ((cy, -sy, 0), (sy, cy, 0), (0, 0, 1)))
        right = quat_to_matrix(rpy_to_quat(*rpy))
        self.assertGreater(max(abs(wrong[i][j] - right[i][j])
                               for i in range(3) for j in range(3)), 0.5)

    def test_armor_plate_mount_axes(self):
        # Plate frame: +x right, +y down, +z into the robot, on the body +X face.
        m = quat_to_matrix(rpy_to_quat(-math.pi / 2, 0, math.pi / 2))
        for axis, want in (((1, 0, 0), (0, 1, 0)), ((0, 1, 0), (0, 0, -1)),
                           ((0, 0, 1), (-1, 0, 0))):
            for got, expected in zip(_apply(m, axis), want):
                self.assertAlmostEqual(got, expected, places=12)

    def test_camera_optical_axes(self):
        # ROS optical: +Z forward (body +X), +X right (body -Y), +Y down (body -Z).
        m = quat_to_matrix(rpy_to_quat(-math.pi / 2, 0, -math.pi / 2))
        for axis, want in (((0, 0, 1), (1, 0, 0)), ((1, 0, 0), (0, -1, 0)),
                           ((0, 1, 0), (0, 0, -1))):
            for got, expected in zip(_apply(m, axis), want):
                self.assertAlmostEqual(got, expected, places=12)

    def test_round_trip(self):
        for rpy in [(0.3, -0.7, 1.9), (-0.0324, -0.0092, 0.0223)]:
            for got, want in zip(quat_to_rpy(rpy_to_quat(*rpy)), rpy):
                self.assertAlmostEqual(got, want, places=12)

    def test_unit_length(self):
        self.assertAlmostEqual(sum(c * c for c in rpy_to_quat(0.3, -0.7, 1.9)), 1.0)


if __name__ == '__main__':
    unittest.main()
