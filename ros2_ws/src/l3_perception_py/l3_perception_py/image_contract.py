import numpy as np


def decode_image(msg):
    """Decode supported ROS Image encodings."""

    formats = {
        "rgb8": ("u1", 3),
        "bgr8": ("u1", 3),
        "mono8": ("u1", 1),
        "16UC1": ("u2", 1),
        "32FC1": ("f4", 1),
    }

    if msg.encoding not in formats:
        raise ValueError("Unsupported encoding")

    h, w = int(msg.height), int(msg.width)

    if h <= 0 or w <= 0:
        raise ValueError("Invalid image dimensions")

    if msg.is_bigendian not in (0, 1):
        raise ValueError("Invalid byte order")

    dtype_code, channels = formats[msg.encoding]

    dtype = np.dtype(dtype_code).newbyteorder(
        ">" if msg.is_bigendian else "<"
    )

    pixel_bytes = dtype.itemsize * channels

    if msg.step < w * pixel_bytes:
        raise ValueError("Invalid row step")

    buffer = bytes(msg.data)

    if len(buffer) != msg.step * h:
        raise ValueError("Invalid data length")

    if channels == 1:
        shape = (h, w)
        strides = (msg.step, dtype.itemsize)
    else:
        shape = (h, w, channels)
        strides = (
            msg.step,
            pixel_bytes,
            dtype.itemsize,
        )

    image = np.ndarray(
        shape=shape,
        dtype=dtype,
        buffer=buffer,
        strides=strides,
    )

    return image.astype(
        dtype.newbyteorder("="),
        copy=True
    )


def rgb_from_msg(msg):
    if msg.encoding not in ("rgb8", "bgr8"):
        raise ValueError("Invalid RGB encoding")

    image = decode_image(msg)

    if msg.encoding == "bgr8":
        image = image[:, :, ::-1]

    return np.ascontiguousarray(image)


def depth_m_from_msg(msg):
    if msg.encoding not in ("16UC1", "32FC1"):
        raise ValueError("Invalid depth encoding")

    depth = decode_image(msg).astype(np.float64)

    if msg.encoding == "16UC1":
        depth *= 0.001

    invalid = ~np.isfinite(depth) | (depth <= 0)

    depth[invalid] = np.nan

    return depth


def mask_from_msg(msg):
    if msg.encoding != "mono8":
        raise ValueError("Invalid mask encoding")

    return decode_image(msg) != 0


def intrinsics_from_info(info, shape):
    """Restricted synthetic pinhole camera contract."""

    if tuple(shape) != (info.height, info.width):
        raise ValueError("CameraInfo size mismatch")

    if info.binning_x not in (0, 1):
        raise ValueError("Unsupported binning")

    if info.binning_y not in (0, 1):
        raise ValueError("Unsupported binning")

    roi = info.roi

    if any((
        roi.x_offset, roi.y_offset,
        roi.width, roi.height,
        roi.do_rectify,
    )):
        raise ValueError("Unsupported ROI")

    d = np.asarray(info.d, dtype=np.float64)

    if not np.isfinite(d).all() or np.any(d != 0):
        raise ValueError("Unsupported distortion")

    k = np.asarray(info.k).reshape(3, 3)

    if not np.isfinite(k).all():
        raise ValueError("Invalid intrinsics")

    fx, fy = k[0, 0], k[1, 1]
    cx, cy = k[0, 2], k[1, 2]

    if fx <= 0 or fy <= 0:
        raise ValueError("Invalid focal length")

    expected = np.array([
        [fx, 0, cx],
        [0, fy, cy],
        [0, 0, 1],
    ])

    if not np.allclose(
        k, expected, rtol=0, atol=1e-9
    ):
        raise ValueError("Unsupported camera model")

    return tuple(map(float, (fx, fy, cx, cy)))
