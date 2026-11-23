"""상자 윗면 덩어리의 모양 재기(box_detector.mask_shape) 단위 시험."""
import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from ts_perception.box_detector import mask_shape      # noqa: E402


def square(side, angle_deg, shape=(240, 320)):
    """영상 가운데에 한 변 side 화소짜리 정사각형을 angle_deg만큼 돌려 그린 마스크."""
    mask = np.zeros(shape, dtype=np.uint8)
    box = cv2.boxPoints(((shape[1] / 2, shape[0] / 2), (side, side), angle_deg))
    cv2.fillPoly(mask, [np.round(box).astype(np.int32)], 1)
    return mask.astype(bool)


def test_axis_aligned_square():
    short, long, angle, fill = mask_shape(square(50, 0))
    assert short == pytest.approx(50, abs=2) and long == pytest.approx(50, abs=2)
    assert angle < 2.0
    assert fill > 0.95


@pytest.mark.parametrize('deg', [10, 25, 40])
def test_rotated_square_keeps_side_and_reports_angle(deg):
    short, long, angle, fill = mask_shape(square(50, deg))
    assert short == pytest.approx(50, abs=3) and long == pytest.approx(50, abs=3)
    assert angle == pytest.approx(deg, abs=3)
    assert fill > 0.9


def test_angle_folds_at_45_degrees():
    assert mask_shape(square(50, 70))[2] == pytest.approx(20, abs=3)


def test_too_few_pixels_gives_none():
    mask = np.zeros((240, 320), dtype=bool)
    mask[10, 10:13] = True
    assert mask_shape(mask) is None
