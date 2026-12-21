import unittest
from unittest.mock import Mock

import numpy as np

from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo

from l3_perception_py.rgbd_adapter import (
    localize_messages,
)

from src.pipeline.os01_single_sample import (
    localize_single_sample,
)


class TestRGBDAdapter(unittest.TestCase):

    def setUp(self):
        bridge = CvBridge()

        rgb = np.zeros(
            (3, 3, 3), dtype=np.uint8
        )

        depth = np.full(
            (3, 3), 1000, dtype=np.uint16
        )

        depth[0, 0] = 0

        mask = np.full(
            (3, 3), 255, dtype=np.uint8
        )

        self.rgb = bridge.cv2_to_imgmsg(
            rgb, "rgb8"
        )

        self.depth = bridge.cv2_to_imgmsg(
            depth, "16UC1"
        )

        depth_f = depth.astype(np.float32) / 1000
        depth_f[0, 0] = np.nan

        self.depth_f = bridge.cv2_to_imgmsg(
            depth_f, "32FC1"
        )

        self.mask = bridge.cv2_to_imgmsg(
            mask, "mono8"
        )

        self.info = CameraInfo()

        self.info.height = 3
        self.info.width = 3

        self.info.k = [
            200.0, 0.0, 1.0,
            0.0, 200.0, 1.0,
            0.0, 0.0, 1.0,
        ]

        for msg in (
            self.rgb,
            self.depth,
            self.depth_f,
            self.mask,
            self.info,
        ):
            msg.header.frame_id = (
                "camera_optical_frame"
            )
            msg.header.stamp.sec = 100
            msg.header.stamp.nanosec = 0

    def run_adapter(self, localizer, depth=None):
        return localize_messages(
            self.rgb,
            self.depth if depth is None else depth,
            self.mask,
            self.info,
            localizer=localizer,
        )

    def test_encoding_geometry_equivalence(self):
        a = self.run_adapter(
            localize_single_sample
        )

        b = self.run_adapter(
            localize_single_sample,
            depth=self.depth_f,
        )

        ca = a["diagnostics"]["centroid_camera_m"]
        cb = b["diagnostics"]["centroid_camera_m"]

        print("\nCENTROID_16UC1_M=", ca)
        print("CENTROID_32FC1_M=", cb)

        np.testing.assert_allclose(
            ca, cb, atol=1e-9
        )

        np.testing.assert_allclose(
            ca,
            [0.000625, 0.000625, 1.0],
            atol=1e-9,
        )

        for report in (a, b):
            self.assertEqual(
                report["valid_point_count"], 8
            )
            self.assertEqual(
                report["frame_id"],
                "camera_optical_frame",
            )
            self.assertIs(
                report["publishable"], False
            )
            self.assertIsNone(
                report["position_m"]
            )

        print("GEOMETRY_EQUIVALENCE_PASS")
        print("DIAGNOSTIC_ONLY_CONTRACT_PASS")

    def test_frame_mismatch(self):
        self.depth.header.frame_id = (
            "another_camera_frame"
        )

        algorithm = Mock()

        with self.assertRaisesRegex(
            ValueError, "FRAME_ID_MISMATCH"
        ):
            self.run_adapter(algorithm)

        algorithm.assert_not_called()

        print("\nFRAME_GATE_PASS")

    def test_timestamp_mismatch(self):
        self.depth.header.stamp.nanosec = 1

        algorithm = Mock()

        with self.assertRaisesRegex(
            ValueError, "TIMESTAMP_MISMATCH"
        ):
            self.run_adapter(algorithm)

        algorithm.assert_not_called()

        print("\nTIMESTAMP_GATE_PASS")

    def test_shape_mismatch(self):
        header = self.mask.header

        self.mask = CvBridge().cv2_to_imgmsg(
            np.zeros((2, 2), dtype=np.uint8),
            "mono8",
        )

        self.mask.header = header

        algorithm = Mock()

        with self.assertRaisesRegex(
            ValueError, "RGBD_SHAPE_MISMATCH"
        ):
            self.run_adapter(algorithm)

        algorithm.assert_not_called()

        print("\nSHAPE_GATE_PASS")


if __name__ == "__main__":
    unittest.main(verbosity=2)
