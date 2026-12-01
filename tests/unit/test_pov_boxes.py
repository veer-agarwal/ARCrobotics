"""Detection boxes over the Robot POV, and the same detections as RViz markers.

The boxes are what /detector/armors carried (the message the tracker consumes), moved from the
detector's pinhole into the pixels of the image the page shows, and sent with the frame they
belong to. Pure Python against dashboard_state.py; the bridge and the page are checked for the
few lines that carry them. No ROS, no browser."""
import http.client
import http.server
import io
import json
import math
import os
import sys
import threading
import unittest

from arc_sim import bridge_relay, launcher, paths

sys.path.insert(0, os.path.join(paths.SIMULATION_DIR, 'arc_dashboard'))
import dashboard_state as ds  # noqa: E402

POV = ds.Pinhole(640, 480, 467.7427, 467.7427, 320.0, 240.0)       # /camera/camera_info, 1.2 rad wide
FACING_CAMERA = ds.OPTICAL_IN_LINK      # a plate straight ahead, face to the camera: its axes are the optical axes


def read(*parts):
    with open(os.path.join(paths.REPO_ROOT, *parts), encoding='utf-8') as handle:
        return handle.read()


def armor(bbox, number=3, confidence=0.95, position=(0.0, 0.1, 1.76)):
    x1, y1, x2, y2 = bbox
    return {'bbox': list(bbox), 'corners': [(x1, y2), (x1, y1), (x2, y1), (x2, y2)], 'confidence': confidence,
            'number': number, 'position': position, 'orientation': (0.0, 0.0, 0.0, 1.0)}


def state():
    s = ds.State()
    s.detector_camera, s.pov_camera, s.plate_model = ds.load_pinhole(), POV, ds.plate_geometry()
    return s


class Cameras(unittest.TestCase):
    def test_the_detector_camera_is_the_file_the_detector_loads(self):
        camera = ds.load_pinhole()
        self.assertEqual(camera, ds.Pinhole(640, 480, 386.8, 386.8, 320.0, 240.0))
        self.assertIn("'camera_config': os.path.join(share, 'config', 'camera.yaml')",
                      read('simulation', 'sentry_autoaim_sim', 'scripts', 'gt_armor_detector.py'))
        self.assertTrue(os.path.samefile(ds.DETECTOR_CAMERA_YAML, os.path.join(
            paths.SIMULATION_DIR, 'sentry_autoaim_sim', 'config', 'camera.yaml')))

    def test_both_cameras_are_at_the_same_mount(self):
        # The rescale is exact only because the two cameras share a position and an axis.
        xacro = read('simulation', 'sentry_sim', 'urdf', 'sentry.urdf.xacro')
        self.assertIn('<origin xyz="0.05 0 0.06" rpy="0 0 0"/>', xacro)
        self.assertEqual(ds.CAMERA_OFFSET_M, (0.05, 0.0, 0.06))
        self.assertIn("'camera_offset_m': [0.05, 0.0, 0.06]",
                      read('simulation', 'sentry_autoaim_sim', 'scripts', 'gt_armor_detector.py'))

    def test_a_detector_pixel_moves_out_from_the_centre_by_the_focal_ratio(self):
        detector = ds.load_pinhole()
        self.assertEqual(ds.rescale_pixel(320, 240, detector, POV), (320.0, 240.0))
        u, v = ds.rescale_pixel(305, 257, detector, POV)
        self.assertAlmostEqual(u, 320 - 15 * 467.7427 / 386.8, places=6)
        self.assertAlmostEqual(v, 240 + 17 * 467.7427 / 386.8, places=6)
        # The same ray: a point 0.2 m right and 0.1 m down at 2 m lands on the rescaled pixel.
        point = [(0.2, 0.1, 2.0)]
        (ud, vd), (up, vp) = ds.project(point, detector)[0], ds.project(point, POV)[0]
        self.assertAlmostEqual(ds.rescale_pixel(ud, vd, detector, POV)[0], up, places=6)
        self.assertAlmostEqual(ds.rescale_pixel(ud, vd, detector, POV)[1], vp, places=6)

    def test_the_plate_model_gives_the_body_and_the_keypoints_the_detector_reports(self):
        model = ds.plate_geometry()
        self.assertEqual(model['body'], (0.14, 0.125))
        self.assertEqual(model['keypoints'], [(-0.0675, 0.0275, 0.0), (-0.0675, -0.0275, 0.0),
                                              (0.0675, -0.0275, 0.0), (0.0675, 0.0275, 0.0)])


class Projection(unittest.TestCase):
    def keypoints_at(self, x, y, z):
        return [(x + dx, y + dy, z) for dx, dy, _ in ds.plate_geometry()['keypoints']]

    def test_a_known_plate_pose_gives_the_expected_pixel_box(self):
        pixels = ds.project(self.keypoints_at(0.0, 0.0, 2.0), POV)
        half_w, half_h = 467.7427 * 0.0675 / 2.0, 467.7427 * 0.0275 / 2.0
        box = ds.pixel_box(pixels, POV)
        for got, want in zip(box, (320 - half_w, 240 - half_h, 320 + half_w, 240 + half_h)):
            self.assertAlmostEqual(got, want, delta=0.06)
        # 0.5 m to the right and 0.2 m below the axis.
        box = ds.pixel_box(ds.project(self.keypoints_at(0.5, 0.2, 2.0), POV), POV)
        self.assertAlmostEqual((box[0] + box[2]) / 2, 320 + 467.7427 * 0.5 / 2.0, delta=0.06)
        self.assertAlmostEqual((box[1] + box[3]) / 2, 240 + 467.7427 * 0.2 / 2.0, delta=0.06)

    def test_a_plate_behind_the_camera_has_no_box(self):
        self.assertIsNone(ds.project(self.keypoints_at(0.0, 0.0, -2.0), POV))
        self.assertIsNone(ds.project(self.keypoints_at(0.0, 0.0, 0.01), POV))        # nearer than the near plane
        self.assertIsNone(ds.pixel_box(None, POV))

    def test_a_plate_outside_the_image_has_no_box(self):
        for x, y in ((3.0, 0.0), (-3.0, 0.0), (0.0, 2.0), (0.0, -2.0)):
            self.assertIsNone(ds.pixel_box(ds.project(self.keypoints_at(x, y, 2.0), POV), POV), (x, y))

    def test_a_partly_visible_plate_is_clipped_to_the_image(self):
        # Centred on the right edge of the image: half of it is in view.
        edge_x = (640 - 320) * 2.0 / 467.7427
        box = ds.pixel_box(ds.project(self.keypoints_at(edge_x, 0.0, 2.0), POV), POV)
        self.assertEqual(box[2], 640.0)
        self.assertAlmostEqual(box[0], 640 - 467.7427 * 0.0675 / 2.0, delta=0.06)
        top = ds.pixel_box(ds.project(self.keypoints_at(0.0, -240 * 2.0 / 467.7427, 2.0), POV), POV)
        self.assertEqual(top[1], 0.0)
        self.assertGreater(top[3], 0.0)

    def test_world_points_reach_the_optical_frame(self):
        identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        # 2 m ahead, 0.5 m to the left, 0.3 m up of a camera at (1, 1, 1) looking along +x.
        self.assertEqual(ds.world_to_optical([1.0, 1.0, 1.0], identity, [3.0, 1.5, 1.3]), [-0.5, -0.30000000000000004, 2.0])

    def test_poses_between_two_samples_are_interpolated(self):
        a, b = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0), (1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        history = [(10.0, a), (10.1, b)]
        mid = ds.pose_between(history, 10.05)
        self.assertAlmostEqual(mid[0], 0.5)
        self.assertAlmostEqual(mid[1], 1.0)
        self.assertEqual(ds.pose_between(history, 9.0), a)          # before the first: the first
        self.assertEqual(ds.pose_between(history, 11.0), b)         # after the last: the last
        self.assertIsNone(ds.pose_between([], 10.0))


class Overlay(unittest.TestCase):
    def test_boxes_are_the_detections_in_the_pov_images_pixels(self):
        s = state()
        s.add_detection(40.000, [armor((305, 257, 335, 271)), armor((400, 250, 420, 262))])
        overlay = s.pov_overlay(40.010)
        self.assertEqual((overlay['w'], overlay['h'], overlay['stamp'], overlay['lag_ms']), (640, 480, 40.01, 10.0))
        self.assertEqual(len(overlay['boxes']), 2)
        self.assertEqual(overlay['boxes'][0]['box'], [301.9, 260.6, 338.1, 277.5])
        self.assertEqual(overlay['boxes'][0]['number'], 3)
        self.assertEqual(overlay['boxes'][0]['confidence'], 0.95)
        self.assertEqual(len(overlay['boxes'][0]['points']), 4)
        self.assertEqual(overlay['note'], '')

    def test_the_state_carries_boxes_only_for_detected_plates(self):
        s = state()
        self.assertEqual(s.pov_overlay(5.0)['boxes'], [])
        self.assertEqual(s.pov_overlay(5.0)['note'], 'no detection yet')
        s.add_detection(5.0, [armor((305, 257, 335, 271))])
        self.assertEqual(len(s.pov_overlay(5.0)['boxes']), 1)
        self.assertEqual(s.armors, 1)
        # Three of four plates face away: the detector lists one, so one box.
        s.add_detection(5.04, [armor((300, 250, 330, 264))])
        self.assertEqual(len(s.pov_overlay(5.04)['boxes']), 1)

    def test_no_boxes_when_the_target_is_hidden(self):
        # The detector publishes nothing while no plate passes its gate; the last boxes must not linger.
        s = state()
        s.add_detection(10.000, [armor((305, 257, 335, 271))])
        self.assertEqual(len(s.pov_overlay(10.030)['boxes']), 1)
        hidden = s.pov_overlay(10.500)
        self.assertEqual(hidden['boxes'], [])
        self.assertIn('no detection for this frame', hidden['note'])
        self.assertIn('500 ms', hidden['note'])

    def test_a_detection_more_than_two_frames_from_the_frame_is_not_drawn(self):
        s = state()
        s.add_detection(20.000, [armor((305, 257, 335, 271))])
        self.assertAlmostEqual(ds.POV_MATCH_S, 2 / 30)
        self.assertEqual(len(s.pov_overlay(20.000 + ds.POV_MATCH_S - 0.001)['boxes']), 1)
        self.assertEqual(s.pov_overlay(20.000 + ds.POV_MATCH_S + 0.001)['boxes'], [])
        self.assertEqual(s.pov_overlay(20.000 - ds.POV_MATCH_S - 0.001)['boxes'], [])       # a frame older than the data

    def test_each_frame_gets_the_detection_nearest_to_it(self):
        s = state()
        for index in range(5):
            s.add_detection(30.0 + index * 0.04, [armor((300 + 10 * index, 257, 330 + 10 * index, 271))])
        first, last = s.pov_overlay(30.005), s.pov_overlay(30.158)
        self.assertLess(first['boxes'][0]['box'][0], last['boxes'][0]['box'][0])
        self.assertEqual(first['lag_ms'], 5.0)
        self.assertEqual(last['lag_ms'], -2.0)                      # the nearest detection is 2 ms after the frame

    def test_a_frame_between_two_detections_gets_the_box_between_them(self):
        # The detector samples half a camera frame out of step, so a moving plate's nearest box is
        # half a frame off. Between two detections the box is placed by time.
        s = state()
        s.add_detection(30.000, [armor((300, 250, 330, 264))])
        s.add_detection(30.033, [armor((333, 250, 363, 264))])               # 33 px to the right 33 ms later
        detector = ds.load_pinhole()
        at = lambda stamp: s.pov_overlay(stamp)                              # noqa: E731
        raw = lambda x: ds.rescale_pixel(x, 0, detector, POV)[0]             # noqa: E731
        self.assertAlmostEqual(at(30.000)['boxes'][0]['box'][0], raw(300), delta=0.06)
        self.assertAlmostEqual(at(30.011)['boxes'][0]['box'][0], raw(311), delta=0.06)
        self.assertAlmostEqual(at(30.022)['boxes'][0]['box'][0], raw(322), delta=0.06)
        self.assertAlmostEqual(at(30.033)['boxes'][0]['box'][0], raw(333), delta=0.06)
        self.assertTrue(at(30.011)['between'])
        self.assertEqual(at(30.011)['lag_ms'], 11.0)                         # still says how far the nearest real one is
        # Past the last detection nothing is extrapolated: the last box as it was.
        self.assertAlmostEqual(at(30.050)['boxes'][0]['box'][0], raw(333), delta=0.06)
        self.assertFalse(at(30.050)['between'])

    def test_a_plate_in_only_one_of_the_two_detections_is_drawn_as_that_detection_has_it(self):
        s = state()
        s.add_detection(30.000, [armor((300, 250, 330, 264))])
        s.add_detection(30.033, [armor((310, 250, 340, 264)), armor((500, 240, 512, 256))])     # a second plate turned into view
        detector = ds.load_pinhole()
        boxes = s.pov_overlay(30.020)['boxes']                               # nearer the second detection
        self.assertEqual(len(boxes), 2)
        self.assertAlmostEqual(boxes[0]['box'][0], ds.rescale_pixel(306.06, 0, detector, POV)[0], delta=0.1)
        self.assertAlmostEqual(boxes[1]['box'][0], ds.rescale_pixel(500, 0, detector, POV)[0], delta=0.06)
        self.assertEqual(len(s.pov_overlay(30.010)['boxes']), 1)             # nearer the first: it had one plate

    def test_two_detections_too_far_apart_are_not_joined(self):
        s = state()
        s.add_detection(30.000, [armor((300, 250, 330, 264))])
        s.add_detection(30.100, [armor((400, 250, 430, 264))])               # a dropout: 100 ms later
        overlay = s.pov_overlay(30.030)
        self.assertFalse(overlay['between'])
        self.assertAlmostEqual(overlay['boxes'][0]['box'][0], ds.rescale_pixel(300, 0, ds.load_pinhole(), POV)[0], delta=0.06)
        s.add_detection(30.300, [armor((500, 250, 530, 264))])
        self.assertEqual(s.pov_overlay(30.200)['boxes'], [])                 # 100 ms from either side: nothing

    def test_the_tracker_pick_is_marked_and_only_that_one(self):
        s = state()
        s.add_detection(40.0, [armor((305, 257, 335, 271)), armor((400, 250, 420, 262))])
        self.assertEqual([b['aimed'] for b in s.pov_overlay(40.0)['boxes']], [False, False])
        s.set_tracker_pick(True, 40.0, (400, 250, 420, 262), track_id=1)
        self.assertEqual([b['aimed'] for b in s.pov_overlay(40.0)['boxes']], [False, True])
        s.set_tracker_pick(False, 0.0, (0, 0, 0, 0), track_id=-1)             # the tracker lost it
        self.assertEqual([b['aimed'] for b in s.pov_overlay(40.0)['boxes']], [False, False])
        s.set_tracker_pick(True, 39.0, (400, 250, 420, 262), track_id=1)      # a pick from a second ago
        self.assertEqual([b['aimed'] for b in s.pov_overlay(40.0)['boxes']], [False, False])

    def test_nothing_is_drawn_before_both_cameras_are_known(self):
        s = state()
        s.pov_camera = None
        s.add_detection(1.0, [armor((305, 257, 335, 271))])
        overlay = s.pov_overlay(1.0)
        self.assertEqual((overlay['boxes'], overlay['truth']), ([], []))
        self.assertEqual(overlay['note'], 'waiting for the camera calibration')

    def test_a_detection_outside_the_pov_image_is_dropped_and_one_on_its_edge_is_clipped(self):
        # The detector's view is wider than the rendered image, so its edge is outside the POV.
        s = state()
        s.add_detection(1.0, [armor((2, 200, 30, 214)), armor((40, 200, 70, 214))])
        boxes = s.pov_overlay(1.0)['boxes']
        self.assertEqual(len(boxes), 1)
        self.assertEqual(boxes[0]['box'][0], 0.0)
        self.assertGreater(boxes[0]['box'][2], 0.0)


class Truth(unittest.TestCase):
    CAMERA = ([0.0, 0.0, 0.0], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])

    def test_the_true_outline_is_the_same_keypoints_from_the_simulators_pose(self):
        s = state()
        s.add_plate(0, 50.0, (2.0, 0.0, 0.0) + FACING_CAMERA)
        truth = s.true_plates(50.0, self.CAMERA)
        self.assertEqual([t['plate'] for t in truth], [0])
        half_w, half_h = 467.7427 * 0.0675 / 2.0, 467.7427 * 0.0275 / 2.0
        for got, want in zip(truth[0]['box'], (320 - half_w, 240 - half_h, 320 + half_w, 240 + half_h)):
            self.assertAlmostEqual(got, want, delta=0.06)
        # The detector, given the same pose, reports the same box: truth and detection coincide.
        detector = ds.load_pinhole()
        pixels = ds.project([(dx, dy, 2.0) for dx, dy, _ in s.plate_model['keypoints']], detector)
        s.add_detection(50.0, [armor((min(p[0] for p in pixels), min(p[1] for p in pixels),
                                      max(p[0] for p in pixels), max(p[1] for p in pixels)))])
        overlay = s.pov_overlay(50.0, self.CAMERA)
        for got, want in zip(overlay['boxes'][0]['box'], overlay['truth'][0]['box']):
            self.assertAlmostEqual(got, want, delta=0.11)

    def test_a_plate_facing_away_or_behind_has_no_outline(self):
        s = state()
        away = ds.quat_mul((0.0, 0.0, 1.0, 0.0), FACING_CAMERA)              # turned half a turn about world z
        s.add_plate(0, 50.0, (2.0, 0.0, 0.0) + away)
        s.add_plate(1, 50.0, (-2.0, 0.0, 0.0) + away)                        # behind the camera, facing it
        self.assertEqual(s.true_plates(50.0, self.CAMERA), [])

    def test_truth_is_taken_at_the_frames_time(self):
        s = state()
        s.add_plate(0, 50.0, (2.0, 0.0, 0.0) + FACING_CAMERA)
        s.add_plate(0, 50.1, (2.0, -0.2, 0.0) + FACING_CAMERA)               # moved 0.2 m to the camera's right
        centre = lambda stamp: sum(s.true_plates(stamp, self.CAMERA)[0]['box'][::2]) / 2       # noqa: E731
        self.assertAlmostEqual(centre(50.0), 320.0, delta=0.1)
        self.assertAlmostEqual(centre(50.05), 320 + 467.7427 * 0.1 / 2.0, delta=0.1)
        self.assertAlmostEqual(centre(50.1), 320 + 467.7427 * 0.2 / 2.0, delta=0.1)
        self.assertEqual(s.plates[0][:3], (2.0, -0.2, 0.0))                  # the map still gets the newest pose

    def test_truth_is_never_listed_as_a_detection(self):
        s = state()
        s.add_plate(0, 50.0, (2.0, 0.0, 0.0) + FACING_CAMERA)
        overlay = s.pov_overlay(50.0, self.CAMERA)
        self.assertEqual(overlay['boxes'], [])
        self.assertEqual(len(overlay['truth']), 1)


class Markers(unittest.TestCase):
    def test_one_outline_per_detected_plate_at_the_pose_the_detector_solved(self):
        s = state()
        self.assertIsNone(s.detection_markers())
        s.add_detection(60.0, [armor((305, 257, 335, 271), position=(0.2, 0.1, 1.76)),
                               armor((400, 250, 420, 262), position=(-0.3, 0.1, 1.9))])
        s.set_tracker_pick(True, 60.0, (305, 257, 335, 271), track_id=4)
        drawn = s.detection_markers()
        self.assertEqual((drawn['frame'], drawn['stamp'], len(drawn['plates'])), ('pitch_link', 60.0, 2))
        first, second = drawn['plates']
        # Optical (x right, y down, z forward) to the link (x forward, y left, z up), from the camera mount.
        for got, want in zip(first['position'], (0.05 + 1.76, 0.0 - 0.2, 0.06 - 0.1)):
            self.assertAlmostEqual(got, want)
        for got, want in zip(first['orientation'], ds.OPTICAL_IN_LINK):
            self.assertAlmostEqual(got, want)
        self.assertEqual((first['aimed'], first['label']), (True, 'AIMED #3 0.95'))
        self.assertEqual((second['aimed'], second['label']), (False, '#3 0.95'))
        # The outline is the plate body from the model, closed.
        self.assertEqual(first['outline'][0], first['outline'][-1])
        xs, ys = [p[0] for p in first['outline']], [p[1] for p in first['outline']]
        self.assertAlmostEqual(max(xs) - min(xs), 0.14)
        self.assertAlmostEqual(max(ys) - min(ys), 0.125)

    def test_the_optical_frame_quaternion_is_the_camera_mount_in_tf(self):
        r = ds.quat_to_matrix(*ds.OPTICAL_IN_LINK)
        for column, axis in enumerate(((0.0, -1.0, 0.0), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0))):      # x right, y down, z forward
            for row in range(3):
                self.assertAlmostEqual(r[row][column], axis[row])

    def test_the_bridge_publishes_only_to_a_subscriber_and_deletes_what_is_gone(self):
        bridge = read('simulation', 'arc_dashboard', 'dashboard_bridge.py')
        self.assertIn("create_publisher(MarkerArray, '/arc/detections/markers', 5)", bridge)
        self.assertIn('wanted = self.marker_pub.get_subscription_count() > 0', bridge)
        self.assertIn('drawn = self.state.detection_markers() if wanted else None', bridge)
        self.assertIn('Marker.DELETE', bridge)
        self.assertIn('Marker.DELETEALL', bridge)
        self.assertIn("m.header.frame_id, m.header.stamp = drawn['frame'], stamp", bridge)
        # No second image: the boxes never go into a picture.
        for forbidden in ('cv2.rectangle', 'cv2.putText', 'cv2.line', 'create_publisher(Image'):
            self.assertNotIn(forbidden, bridge)

    def test_open_rviz_shows_the_markers_without_setup(self):
        config = read('simulation', 'sentry_autoaim_sim', 'rviz', 'combined.rviz')
        self.assertIn('Value: /arc/detections/markers', config)
        self.assertIn('detected_plate: true', config)
        self.assertIn('Value: /aim/markers', config)                 # the display that was there stays
        from arc_sim.backends import gazebo
        self.assertIn("('sentry_autoaim_sim', 'combined.rviz') if combined(scenario)",
                      read('arc_sim', 'backends', 'gazebo.py'))
        self.assertTrue(callable(gazebo.combined))


class WithTheFrame(unittest.TestCase):
    """The boxes travel with their frame: one header on the camera reply, passed through unchanged."""

    def test_the_bridge_sends_the_frames_own_boxes(self):
        bridge = read('simulation', 'arc_dashboard', 'dashboard_bridge.py')
        self.assertIn("self.send_header('X-Arc-Pov', pov)", bridge)
        self.assertIn('jpeg, stamp = bridge.frame_to_serve()', bridge)
        self.assertIn('bridge.state.pov_overlay(*bridge.frame_camera(stamp))', bridge)
        self.assertIn("self.frames.append((self.jpeg, Time.from_msg(msg.header.stamp), time.monotonic()))", bridge)
        # A frame waits for its own detection and TF, but never for long.
        self.assertIn('if now - encoded > 0.25 or (self.tf.can_transform(', bridge)
        self.assertIn("self.tf.lookup_transform(self.world, 'pitch_link', stamp)", bridge)
        self.assertIn('self.state.add_detection(Time.from_msg(msg.header.stamp).nanoseconds / 1e9, armors)', bridge)
        self.assertIn("'/detector/armors', self.on_armors", bridge)
        # The camera's intrinsics are read once and the topic is then left alone.
        self.assertIn('self.destroy_subscription(subscription)', bridge)

    def test_a_reply_is_still_the_three_values_it_was(self):
        reply = bridge_relay.Reply(200, b'jpeg', 'image/jpeg', '{"boxes":[]}')
        self.assertEqual(reply, (200, b'jpeg', 'image/jpeg'))
        status, body, kind = reply
        self.assertEqual((status, body, kind, reply.pov), (200, b'jpeg', 'image/jpeg', '{"boxes":[]}'))
        self.assertIsNone(bridge_relay.Reply(404, b'', 'application/json').pov)

    def serve_bridge(self, pov):
        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                if pov:
                    self.send_header('X-Arc-Pov', pov)
                self.send_header('Content-Length', '4')
                self.end_headers()
                self.wfile.write(b'jpeg')
        server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return server.server_address[1]

    def test_the_header_comes_through_the_direct_fetch_and_the_relay(self):
        pov = json.dumps({'stamp': 1.5, 'boxes': [{'box': [1, 2, 3, 4]}]})
        port = self.serve_bridge(pov)
        direct = bridge_relay.fetch(port, '/camera.jpg')
        self.assertEqual((direct, direct.pov), ((200, b'jpeg', 'image/jpeg'), pov))
        # The container side of the relay: one JSON line per request, with the header when there is one.
        sink = io.StringIO()
        bridge_relay.serve(port, [json.dumps({'path': '/camera.jpg'}) + '\n'], sink)
        self.assertEqual(json.loads(sink.getvalue())['pov'], pov)
        plain = self.serve_bridge(None)
        sink = io.StringIO()
        bridge_relay.serve(plain, [json.dumps({'path': '/camera.jpg'}) + '\n'], sink)
        self.assertNotIn('pov', json.loads(sink.getvalue()))
        self.assertIsNone(bridge_relay.fetch(plain, '/camera.jpg').pov)

    def test_the_launcher_passes_it_to_the_page(self):
        pov = '{"stamp":2.0,"boxes":[]}'

        class Fake:
            token = 'secret'

            def live_camera_frame(self):
                return b'jpeg', pov
        port = [0]
        server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), launcher.make_handler(Fake(), port))
        port[0] = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        conn = http.client.HTTPConnection('127.0.0.1', port[0], timeout=5)
        conn.request('GET', '/api/live/camera.jpg', headers={'X-Arc-Token': 'secret', 'Host': f'127.0.0.1:{port[0]}'})
        response = conn.getresponse()
        self.assertEqual((response.status, response.read(), response.getheader('X-Arc-Pov')), (200, b'jpeg', pov))
        conn.close()

    def test_an_older_bridge_without_the_header_still_shows_the_camera(self):
        class Old(launcher.Launcher):
            def __init__(self):
                pass

            def _bridge(self, path, timeout=1.0, body=None):
                return (200, b'jpeg', 'image/jpeg'), None           # a plain tuple, as before this change
        self.assertEqual(Old().live_camera_frame(), (b'jpeg', None))
        self.assertEqual(Old().live_camera(), b'jpeg')


class Page(unittest.TestCase):
    def setUp(self):
        self.page = read('arc_sim', 'launcher.html')

    def test_the_boxes_are_a_canvas_over_the_image_and_under_the_hud(self):
        self.assertIn('<canvas class="pov-boxes" id="pov-boxes" aria-hidden="true"></canvas>', self.page)
        box = self.page[self.page.index('<div class="pov" id="pov-box">'):self.page.index('<div class="pov-tools" id="pov-tools">')]
        self.assertLess(box.index('id="pov"'), box.index('id="typec-hud"'))
        self.assertIn('id="typec-hud"', box)                          # the Type C HUD is still there
        self.assertIn('.pov canvas.pov-boxes { position: absolute; inset: 0; width: 100%; height: 100%; z-index: 1;', self.page)
        self.assertIn('.typec-hud { position: absolute; inset: 0; z-index: 2;', self.page)

    def test_the_switches(self):
        self.assertIn('<label><input type="checkbox" id="pov-boxes-on" checked> Show detection boxes</label>', self.page)
        self.assertRegex(self.page, r'<label class="dev"[^>]*><input type="checkbox" id="pov-truth-on"> True plate outline</label>')
        self.assertIn('$("pov-boxes-on").checked = storageGet("arcPovBoxes") !== "off";', self.page)       # on by default
        self.assertIn('$("pov-truth-on").checked = storageGet("arcPovTruth") === "on";', self.page)         # off by default
        self.assertIn('storageSet("arcPovBoxes", $("pov-boxes-on").checked ? "on" : "off")', self.page)
        self.assertIn('truthOn = !document.body.classList.contains("mode-operator") && $("pov-truth-on").checked', self.page)

    def test_a_frames_boxes_are_shown_with_that_frame(self):
        poll = self.page[self.page.index('async function pollCamera() {'):]
        poll = poll[:poll.index('\n}\n')]
        self.assertIn('response.headers.get("X-Arc-Pov")', poll)
        self.assertIn('povOverlay = overlay; drawPovBoxes(); };', poll)             # in the image's own load handler
        self.assertLess(poll.index('img.onload'), poll.index('img.src = url'))
        self.assertIn('povOverlay = null; drawPovBoxes(); };', poll)                # no image, no boxes

    def test_they_stay_aligned_and_dim_with_old_data(self):
        draw = self.page[self.page.index('function drawPovBoxes() {'):self.page.index('$("pov-boxes-on").checked =')]
        self.assertIn('const k = Math.min(W / o.w, H / o.h), left = (W - o.w * k) / 2, top = (H - o.h * k) / 2;', draw)
        self.assertIn('new ResizeObserver(drawPovBoxes).observe($("pov-box"));', self.page)
        self.assertIn('body.stale .hud-tile, body.stale #map-box canvas, body.stale #pov-box { opacity: 0.4; }', self.page)
        # The aimed plate differs by more than colour; truth is dashed and labelled.
        self.assertIn('ctx.lineWidth = d.aimed ? 3 : 1.5;', draw)
        self.assertIn('d.aimed ? "AIMED" : ""', draw)
        self.assertIn('ctx.setLineDash([5, 4]);', draw)
        self.assertIn('label(`truth ${t.plate}`', draw)
        self.assertNotIn('live.truth', draw)                            # boxes never come from the map's truth

    def test_the_new_layout_takes_the_switches_with_the_camera(self):
        self.assertIn('<span data-take="pov-tools"></span>\n          <span data-take="pov-box"></span>', self.page)


if __name__ == '__main__':
    unittest.main()
