"""Behavior tests for pixel → world conversion (no Gazebo / rclpy required)."""

import math

import pytest

from mycobot_sim_projects.vision_geometry import convert_pixel_to_world

# Defaults matching overhead_camera in mycobot_table.sdf / pixel_to_world node.
CAMERA = {
    "camera_x": 0.30,
    "camera_y": -0.25,
    "camera_z": 0.895,
    "object_z": 0.0075,
    "fx": 554.26,
    "fy": 554.26,
    "cx": 320.0,
    "cy": 240.0,
}


@pytest.mark.behavior
def test_optical_centre_maps_to_camera_xy():
    x, y, z = convert_pixel_to_world(320.0, 240.0, **CAMERA)
    assert z == pytest.approx(CAMERA["object_z"])
    assert x == pytest.approx(CAMERA["camera_x"])
    assert y == pytest.approx(CAMERA["camera_y"])


@pytest.mark.behavior
def test_pixel_above_centre_increases_world_x():
    depth = CAMERA["camera_z"] - CAMERA["object_z"]
    # 10 pixels toward image top (smaller v) → +X on the table.
    x, y, _ = convert_pixel_to_world(320.0, 230.0, **CAMERA)
    expected_x = CAMERA["camera_x"] + 10.0 * depth / CAMERA["fy"]
    assert x == pytest.approx(expected_x)
    assert y == pytest.approx(CAMERA["camera_y"])


@pytest.mark.behavior
def test_pixel_right_of_centre_decreases_world_y():
    depth = CAMERA["camera_z"] - CAMERA["object_z"]
    x, y, _ = convert_pixel_to_world(330.0, 240.0, **CAMERA)
    expected_y = CAMERA["camera_y"] - 10.0 * depth / CAMERA["fx"]
    assert x == pytest.approx(CAMERA["camera_x"])
    assert y == pytest.approx(expected_y)


@pytest.mark.behavior
def test_rejects_zero_focal_length():
    with pytest.raises(ValueError):
        convert_pixel_to_world(320.0, 240.0, **{**CAMERA, "fx": 0.0})


@pytest.mark.behavior
def test_depth_scales_offset():
    shallow = {**CAMERA, "camera_z": CAMERA["object_z"] + 0.5}
    deep = {**CAMERA, "camera_z": CAMERA["object_z"] + 1.0}
    _, y_shallow, _ = convert_pixel_to_world(420.0, 240.0, **shallow)
    _, y_deep, _ = convert_pixel_to_world(420.0, 240.0, **deep)
    # Doubling depth doubles the |Δy| from camera_y.
    assert math.isclose(
        abs(y_deep - CAMERA["camera_y"]),
        2.0 * abs(y_shallow - CAMERA["camera_y"]),
        rel_tol=1e-9,
    )
