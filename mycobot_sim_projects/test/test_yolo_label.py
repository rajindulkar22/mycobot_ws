"""Behavior tests for YOLO label line generation."""

import pytest

from mycobot_sim_projects.vision_geometry import format_yolo_label


@pytest.mark.behavior
def test_full_frame_box_is_unit_square():
    label = format_yolo_label(0, (0, 0, 640, 480), 640, 480)
    class_id, cx, cy, w, h = label.split()
    assert class_id == "0"
    assert float(cx) == pytest.approx(0.5)
    assert float(cy) == pytest.approx(0.5)
    assert float(w) == pytest.approx(1.0)
    assert float(h) == pytest.approx(1.0)


@pytest.mark.behavior
def test_centred_quarter_box():
    # 160×120 box centred in 640×480 → cx=0.5, cy=0.5, w=0.25, h=0.25
    label = format_yolo_label(2, (240, 180, 400, 300), 640, 480)
    class_id, cx, cy, w, h = label.split()
    assert class_id == "2"
    assert float(cx) == pytest.approx(0.5)
    assert float(cy) == pytest.approx(0.5)
    assert float(w) == pytest.approx(0.25)
    assert float(h) == pytest.approx(0.25)


@pytest.mark.behavior
def test_six_decimal_places():
    label = format_yolo_label(1, (10, 20, 30, 40), 100, 100)
    parts = label.split()
    assert len(parts) == 5
    for value in parts[1:]:
        assert len(value.split(".")[1]) == 6


@pytest.mark.behavior
def test_rejects_invalid_image_size():
    with pytest.raises(ValueError):
        format_yolo_label(0, (0, 0, 10, 10), 0, 100)


@pytest.mark.behavior
def test_rejects_bad_box_arity():
    with pytest.raises(ValueError):
        format_yolo_label(0, (0, 0, 10), 100, 100)
