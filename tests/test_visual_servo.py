"""Checks for the IBVS point model independent of the grasp scenes."""
import unittest

import cv2
import numpy as np

from src.aruco_markers import ArucoTracker, TAGS, UNIT_CORNERS
from src.visual_servo import corner_interaction, interaction_matrix, point_features, servo_mode


class VisualServoTest(unittest.TestCase):
    def test_interaction_matrix_matches_motion_of_camera(self):
        point = np.array([.034, -.025, .163])
        twist = np.array([.10, -.08, .06, .64, -.28, .46])
        # A static point moves oppositely to the camera translation and rotation.
        dpoint = -twist[:3] - np.cross(twist[3:], point)
        h = 1e-6
        difference = (point_features(point + h*dpoint) - point_features(point - h*dpoint)) / (2*h)
        np.testing.assert_allclose(interaction_matrix(point) @ twist, difference, atol=1e-9)

    def test_four_corners_change_scale_without_center_motion(self):
        tracker = ArucoTracker(300., np.array([80.5, 60.5]))
        optical_to_world = np.diag([1., -1., -1.])
        offsets = TAGS[0].size * UNIT_CORNERS @ optical_to_world
        expected = []
        for depth in (.30, .18):
            pixels = tracker.focal * point_features(offsets + [0, 0, depth]) + tracker.principal
            measured = tracker.measure(pixels, TAGS[0].size, np.eye(3), optical_to_world, np.zeros(3))
            self.assertIsNotNone(measured)
            self.assertAlmostEqual(measured.center[2], depth)
            vals = point_features(measured.corners)
            np.testing.assert_allclose(vals.mean(axis=0), [0, 0], atol=1e-10)
            expected.append((vals, measured.corners))
        far, near = expected
        error = (far[0] - near[0]).ravel()
        self.assertGreater(np.linalg.norm(error), .04)
        v = np.linalg.lstsq(corner_interaction(far[1])[:, :3], -error, rcond=None)[0]
        self.assertGreater(v[2], 0)  # correct approach when only apparent size changes

    def test_aruco_keeps_decoded_corner_order_and_filters_ids(self):
        tracker = ArucoTracker(350., np.array([159.5, 119.5]))
        aruco = cv2.aruco
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        image = np.full((240, 320), 255, dtype=np.uint8)
        tag = aruco.generateImageMarker(dictionary, TAGS[0].tag_id, 72)
        image[40:112, 50:122] = np.rot90(tag, k=1)
        image[50:122, 200:272] = aruco.generateImageMarker(dictionary, 42, 72)
        found = tracker.detect(cv2.cvtColor(image, cv2.COLOR_GRAY2RGB))
        self.assertEqual(set(found), {TAGS[0].tag_id})
        np.testing.assert_allclose(found[TAGS[0].tag_id],
                                   [[49.5, 111.5], [49.5, 39.5], [121.5, 39.5], [121.5, 111.5]], atol=.65)

    def test_tilted_tag_pose_keeps_corners_and_outward_normal(self):
        tracker = ArucoTracker(650., np.array([479.5, 359.5]))
        size = TAGS[0].size
        rot = np.diag([1., -1., -1.])
        tilted = cv2.Rodrigues(np.array([.22, -.31, .12]))[0]
        center = np.array([.03, .04, .20])
        expected = center + size * UNIT_CORNERS @ (rot @ tilted).T
        pixels = tracker.focal * point_features(expected) + tracker.principal
        measured = tracker.measure(pixels, size, np.eye(3), rot, np.zeros(3))
        self.assertIsNotNone(measured)
        np.testing.assert_allclose(measured.center, center, atol=1e-9)
        np.testing.assert_allclose(measured.corners, expected, atol=1e-9)
        np.testing.assert_allclose(measured.normal, tilted[:, 2], atol=1e-9)

    def test_mode_validation_and_legacy_default(self):
        self.assertEqual(servo_mode({}), 'pbvs')
        self.assertEqual(servo_mode({'servo_mode': 'ibvs'}), 'ibvs')
        with self.assertRaisesRegex(ValueError, 'vision.servo_mode'):
            servo_mode({'servo_mode': 'wrong'})
