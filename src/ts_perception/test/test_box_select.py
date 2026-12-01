"""상자 윗면 고르기(box_detector.select_top_mask) 단위 시험: 합성 깊이 영상(받침면 0.50 m)."""
import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from ts_perception.box_detector import mask_shape, select_top_mask      # noqa: E402

PLANE = 0.50


def scene():
    depth = np.full((240, 320), PLANE, dtype=np.float32)
    return depth


def pick(depth):
    return select_top_mask(depth, np.isfinite(depth), PLANE, 0.05, 0.16, 150)


def test_single_box_is_found_as_before():
    depth = scene()
    depth[90:150, 130:190] = 0.40                       # 상자 윗면(10 cm 솟음) 60×60
    m = pick(depth)
    assert m.sum() == 3600


def test_tray_rim_touching_box_is_cut_off():
    # 적재함 테두리(6 cm 솟음, 가늘고 김)가 상자에 붙어 있다: 예전에는 한 덩어리로 묶여 긴 변이 크게 나왔다
    depth = scene()
    depth[90:150, 130:190] = 0.40
    depth[60:240, 190:205] = 0.44
    m = pick(depth)
    short, long, _, _ = mask_shape(m)
    assert short == pytest.approx(60, abs=2) and long == pytest.approx(60, abs=2)


def test_long_rim_larger_than_box_is_not_chosen():
    # 테두리가 상자보다 넓어도(15×300 = 4500 > 3600) 상자처럼 생기지 않았으면 고르지 않는다
    depth = scene()
    depth[100:160, 100:160] = 0.40
    depth[0:240, 300:315] = 0.44
    depth[225:240, 0:320] = 0.44
    m = pick(depth)
    rows, cols = np.nonzero(m)
    assert m.sum() == 3600 and cols.max() < 200


def test_two_boxes_side_by_side_pick_one():
    # 적재함에 상자 둘(5 cm 간격): 둘 중 하나만(붙여서 0.25 m짜리로 묶지 않는다)
    depth = scene()
    depth[90:150, 60:120] = 0.40
    depth[90:150, 150:210] = 0.40
    m = pick(depth)
    short, long, _, _ = mask_shape(m)
    assert long == pytest.approx(60, abs=2)


def test_tilted_top_within_band_kept_whole():
    # 카메라가 조금 기울어 윗면 깊이가 1.5 cm 퍼져도 윗면 전체를 남긴다
    depth = scene()
    ramp = np.linspace(0.393, 0.407, 60, dtype=np.float32)
    depth[90:150, 130:190] = ramp[np.newaxis, :]
    m = pick(depth)
    assert m.sum() > 3400


def test_nothing_raised_gives_empty():
    m = pick(scene())
    assert not m.any()
