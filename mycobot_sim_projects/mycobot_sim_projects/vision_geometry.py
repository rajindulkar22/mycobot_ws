"""Pure geometry helpers for vision → world and YOLO label formatting.

These functions are intentionally free of ROS imports so unit tests can run
without initializing rclpy.
"""

from __future__ import annotations

from typing import Sequence, Tuple


def convert_pixel_to_world(
    u: float,
    v: float,
    *,
    camera_x: float,
    camera_y: float,
    camera_z: float,
    object_z: float,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> Tuple[float, float, float]:
    """Map a downward-facing camera pixel to a table-plane world point.

    Matches the pinhole inversion used by ``pixel_to_world.PixelToWorld``:
    image +v is world −X relative to the optical centre for this mount, and
    image +u is world −Y.
    """
    if fx == 0.0 or fy == 0.0:
        raise ValueError("Camera focal lengths fx and fy must be non-zero")

    depth = camera_z - object_z
    world_x = camera_x + (cy - v) * depth / fy
    world_y = camera_y - (u - cx) * depth / fx
    return world_x, world_y, object_z


def format_yolo_label(
    class_id: int,
    box: Sequence[float],
    image_width: int,
    image_height: int,
) -> str:
    """Format one YOLO detection line: ``class cx cy w h`` (normalized)."""
    if image_width <= 0 or image_height <= 0:
        raise ValueError("image_width and image_height must be positive")
    if len(box) != 4:
        raise ValueError("box must be (x1, y1, x2, y2)")

    x1, y1, x2, y2 = box
    centre_x = ((x1 + x2) / 2.0) / image_width
    centre_y = ((y1 + y2) / 2.0) / image_height
    width = (x2 - x1) / image_width
    height = (y2 - y1) / image_height

    return (
        f"{class_id} "
        f"{centre_x:.6f} "
        f"{centre_y:.6f} "
        f"{width:.6f} "
        f"{height:.6f}"
    )
