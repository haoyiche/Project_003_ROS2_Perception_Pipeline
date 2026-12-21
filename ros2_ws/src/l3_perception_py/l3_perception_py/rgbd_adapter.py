from .image_contract import (
    rgb_from_msg,
    depth_m_from_msg,
    mask_from_msg,
    intrinsics_from_info,
)


def validate_headers(*messages):
    frames = [
        msg.header.frame_id
        for msg in messages
    ]

    if not frames[0].strip():
        raise ValueError("EMPTY_FRAME_ID")

    if len(set(frames)) != 1:
        raise ValueError("FRAME_ID_MISMATCH")

    stamps = [
        (
            msg.header.stamp.sec,
            msg.header.stamp.nanosec,
        )
        for msg in messages
    ]

    if len(set(stamps)) != 1:
        raise ValueError("TIMESTAMP_MISMATCH")

    return frames[0]


def localize_messages(
    rgb_msg,
    depth_msg,
    mask_msg,
    camera_info,
    *,
    localizer,
):
    # Stage 1: Validate metadata.
    frame_id = validate_headers(
        rgb_msg,
        depth_msg,
        mask_msg,
        camera_info,
    )

    # Stage 2: Decode image messages.
    rgb = rgb_from_msg(rgb_msg)
    depth_m = depth_m_from_msg(depth_msg)
    mask = mask_from_msg(mask_msg)

    # Stage 3: Validate image shapes.
    if (
        rgb.shape[:2] != depth_m.shape
        or mask.shape != depth_m.shape
    ):
        raise ValueError("RGBD_SHAPE_MISMATCH")

    fx, fy, cx, cy = intrinsics_from_info(
        camera_info,
        depth_m.shape,
    )

    # Stage 4: Invoke the existing algorithm.
    report = localizer(
        rgb,
        depth_m,
        mask,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        frame_id=frame_id,
    )

    # Stage 5: Preserve diagnostic-only contract.
    if (
        report["publishable"] is not False
        or report["position_m"] is not None
        or report["frame_id"] != frame_id
    ):
        raise RuntimeError(
            "LOCALIZER_CONTRACT_VIOLATION"
        )

    return report
