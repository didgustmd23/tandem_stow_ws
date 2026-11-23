"""YOLO 추론 앞뒤 처리의 단위 시험. 모델 없이 돈다: 모델 출력을 손으로 만들어 넣는다."""
import numpy as np
import pytest

from ts_perception import yolo_decode as Y


def raw(rows, total=50):
    """모델 출력 (1, 4+3, N). rows = [(cx, cy, w, h, [점수 3개])], 나머지는 점수 0."""
    out = np.zeros((1, 7, total), np.float32)
    for i, (cx, cy, w, h, scores) in enumerate(rows):
        out[0, :, i] = [cx, cy, w, h, *scores]
    return out


def test_letterbox_keeps_the_ratio_and_pads():
    image = np.full((240, 320, 3), 200, np.uint8)
    blob, scale, left, top = Y.letterbox(image, (320, 320))
    assert blob.shape == (1, 3, 320, 320) and blob.dtype == np.float32
    assert (scale, left, top) == (1.0, 0, 40)
    assert blob[0, 0, 0, 0] == pytest.approx(Y.PAD_VALUE / 255) and blob[0, 0, 160, 160] == pytest.approx(200 / 255)
    blob, scale, left, top = Y.letterbox(np.zeros((480, 640, 3), np.uint8), (256, 320))
    assert (scale, left, top) == (0.5, 0, 8) and blob.shape == (1, 3, 256, 320)


def test_decode_maps_back_to_the_original_image():
    """320×240 영상을 320×320에 넣으면 위아래로 40화소 여백이 생긴다. 상자는 그만큼 되돌려야 한다."""
    found = Y.decode(raw([(160, 160, 100, 60, [0.1, 0.9, 0.0])]), 1.0, 0, 40, 320, 240)
    assert len(found) == 1
    class_id, score, u0, v0, u1, v1 = found[0]
    assert class_id == 1 and score == pytest.approx(0.9)
    assert (u0, v0, u1, v1) == pytest.approx((110, 90, 210, 150))


def test_decode_accepts_both_layouts_and_scales():
    out = raw([(80, 64, 40, 20, [0.8, 0, 0])])
    a = Y.decode(out, 0.5, 0, 8, 640, 480)
    b = Y.decode(out[0].T, 0.5, 0, 8, 640, 480)
    assert a == b and a[0][2:] == pytest.approx((120, 92, 200, 132))


def test_low_scores_are_dropped_and_boxes_are_clipped():
    out = raw([(160, 160, 100, 60, [0.2, 0.1, 0.0]), (10, 50, 60, 40, [0.0, 0.0, 0.7])])
    found = Y.decode(out, 1.0, 0, 40, 320, 240, conf=0.35)
    assert len(found) == 1 and found[0][0] == 2
    assert found[0][2] == 0.0 and found[0][3] == 0.0             # 영상 밖으로 나간 부분은 잘라 낸다
    assert Y.decode(raw([]), 1.0, 0, 40, 320, 240) == []


def test_nms_removes_duplicates_within_a_class_only():
    out = raw([(100, 100, 50, 50, [0.9, 0, 0]), (102, 101, 50, 50, [0.8, 0, 0]),     # 같은 상자를 두 번
               (100, 100, 50, 50, [0, 0.7, 0]),                                     # 같은 자리의 다른 클래스
               (220, 100, 50, 50, [0.6, 0, 0])])                                    # 떨어진 상자
    found = Y.decode(out, 1.0, 0, 0, 320, 320)
    assert [(f[0], round(f[1], 1)) for f in found] == [(0, 0.9), (1, 0.7), (0, 0.6)]


def test_iou_and_nms_basics():
    boxes = np.array([[0, 0, 10, 10], [5, 0, 15, 10], [20, 20, 30, 30]], float)
    assert Y.iou_one_to_many(boxes[0], boxes) == pytest.approx([1.0, 1 / 3, 0.0])
    assert Y.nms(boxes, np.array([0.5, 0.9, 0.1]), 0.3) == [1, 2]
    assert Y.nms(boxes, np.array([0.5, 0.9, 0.1]), 0.5) == [1, 0, 2]


def test_box_point_uses_the_median_depth_at_the_centre():
    depth = np.full((240, 320), 5.0, np.float32)
    depth[100:140, 140:180] = 2.0                                # 물체
    depth[118:122, 158:162] = np.inf                             # 구멍
    fx = 221.765
    x, y, z = Y.box_point(depth, (130, 90, 190, 150), fx, fx, 160, 120)
    assert z == pytest.approx(2.0) and x == pytest.approx(0.0) and y == pytest.approx(0.0)
    x, y, z = Y.box_point(np.full((240, 320), 3.0, np.float32), (260, 20, 300, 60), fx, fx, 160, 120)
    assert x == pytest.approx((280 - 160) / fx * 3.0) and y == pytest.approx((40 - 120) / fx * 3.0)
    assert Y.box_point(np.full((240, 320), np.inf, np.float32), (10, 10, 50, 50), fx, fx, 160, 120) is None


def test_average_precision():
    assert Y.average_precision([(0.9, True), (0.8, True)], 2) == pytest.approx(1.0)
    assert Y.average_precision([(0.9, False), (0.8, True)], 1) == pytest.approx(0.5)
    assert Y.average_precision([(0.9, True)], 2) == pytest.approx(0.5)          # 하나를 놓쳤다
    assert Y.average_precision([], 3) == 0.0
    assert np.isnan(Y.average_precision([(0.9, False)], 0))


def test_match_uses_each_truth_once():
    truth = [(0, 0, 10, 10), (50, 50, 60, 60)]
    found = [(0.9, (0, 0, 10, 10)), (0.8, (1, 0, 11, 10)), (0.7, (50, 50, 60, 61)), (0.6, (100, 100, 110, 110))]
    assert Y.match(found, truth, 0.5) == [(0.9, True), (0.8, False), (0.7, True), (0.6, False)]
    assert Y.match(found[:1], [], 0.5) == [(0.9, False)]
    assert Y.match([(0.9, (0, 0, 10, 20))], truth, 0.75) == [(0.9, False)]      # 겹침 0.5 < 0.75
