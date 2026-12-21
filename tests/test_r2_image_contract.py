import unittest
import numpy as np

from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo

from l3_perception_py.image_contract import (
    decode_image,
    rgb_from_msg,
    depth_m_from_msg,
    mask_from_msg,
    intrinsics_from_info,
)


class TestImageContract(unittest.TestCase):

    def setUp(self):
        self.bridge = CvBridge()

    def test_depth_encoding_equivalence(self):
        a = np.array(
            [[1000, 0], [2000, 1500]],
            dtype=np.uint16,
        )

        b = np.array(
            [[1.0, np.nan], [2.0, 1.5]],
            dtype=np.float32,
        )

        da = depth_m_from_msg(
            self.bridge.cv2_to_imgmsg(a, "16UC1")
        )

        db = depth_m_from_msg(
            self.bridge.cv2_to_imgmsg(b, "32FC1")
        )

        print("\nDEPTH_A_M=", da)
        print("DEPTH_B_M=", db)
        print("VALID_COUNT=", np.isfinite(da).sum())

        np.testing.assert_allclose(
            da, db, equal_nan=True
        )

        self.assertEqual(
            int(np.isfinite(da).sum()), 3
        )

    def test_invalid_depth(self):
        raw = np.array(
            [[0, -1, np.nan, np.inf, -np.inf, 2]],
            dtype=np.float32,
        )

        depth = depth_m_from_msg(
            self.bridge.cv2_to_imgmsg(raw, "32FC1")
        )

        self.assertTrue(
            np.isnan(depth[0, :5]).all()
        )

        self.assertEqual(depth[0, 5], 2)

    def test_rgb_channel_order(self):
        bgr = np.array(
            [[[0, 0, 255]]], dtype=np.uint8
        )

        rgb = rgb_from_msg(
            self.bridge.cv2_to_imgmsg(bgr, "bgr8")
        )

        np.testing.assert_array_equal(
            rgb, [[[255, 0, 0]]]
        )

    def test_mask_conversion(self):
        raw = np.array(
            [[0, 255], [1, 0]], dtype=np.uint8
        )

        mask = mask_from_msg(
            self.bridge.cv2_to_imgmsg(raw, "mono8")
        )

        self.assertEqual(mask.dtype, np.bool_)

        np.testing.assert_array_equal(
            mask,
            [[False, True], [True, False]]
        )

    def test_padded_big_endian_depth(self):
        msg = Image()

        msg.height = 2
        msg.width = 2
        msg.encoding = "16UC1"
        msg.is_bigendian = 1
        msg.step = 6

        row1 = np.array(
            [1000, 2000], dtype=">u2"
        ).tobytes()

        row2 = np.array(
            [3000, 4000], dtype=">u2"
        ).tobytes()

        padding = b"\xff\xff"

        msg.data = list(
            row1 + padding + row2 + padding
        )

        image = decode_image(msg)

        print("\nPADDED_BIG_ENDIAN_RAW=", image)

        np.testing.assert_array_equal(
            image,
            [[1000, 2000], [3000, 4000]]
        )

    def test_invalid_image_contract(self):
        msg = Image()
        msg.height = 2
        msg.width = 2
        msg.encoding = "16UC1"
        msg.step = 3

        with self.assertRaises(ValueError):
            decode_image(msg)

        msg.step = 4
        msg.data = [0, 0]

        with self.assertRaises(ValueError):
            decode_image(msg)

        msg.encoding = "mono16"

        with self.assertRaises(ValueError):
            depth_m_from_msg(msg)

    def test_camera_info(self):
        info = CameraInfo()

        info.height = 480
        info.width = 640

        info.k = [
            500.0, 0.0, 320.0,
            0.0, 500.0, 240.0,
            0.0, 0.0, 1.0,
        ]

        values = intrinsics_from_info(
            info, (480, 640)
        )

        print("\nINTRINSICS=", values)

        self.assertEqual(
            values, (500, 500, 320, 240)
        )

        with self.assertRaises(ValueError):
            intrinsics_from_info(info, (240, 320))

        info.k[0] = 0.0

        with self.assertRaises(ValueError):
            intrinsics_from_info(info, (480, 640))


if __name__ == "__main__":
    unittest.main(verbosity=2)
