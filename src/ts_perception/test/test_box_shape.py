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


def test_fold_quarter_keeps_the_angle_within_45_degrees():
    import math
    from ts_perception.box_detector import fold_quarter
    for degrees, expected in [(0, 0), (30, 30), (45, 45), (50, -40), (90, 0), (100, 10), (-30, -30), (-45, 45), (-50, 40),
                              (180, 0), (135, 45), (-100, -10)]:
        assert math.degrees(fold_quarter(math.radians(degrees))) == pytest.approx(expected, abs=1e-6), degrees


def test_edge_yaw_follows_the_camera_orientation():
    """아래를 보는 카메라에서 본 변의 방향을 차체 기준으로 옮긴다. 카메라가 z축 둘레로 돌면 같은 영상의 각도도 그만큼 달라진다."""
    import math
    import numpy as np
    from ts_perception.box_detector import edge_yaw_in_base

    def looking_down(spin):
        # 링크의 x(보는 방향)가 차체의 -z, 링크의 y(영상의 왼쪽)가 차체에서 spin만큼 돈 방향
        y = np.array([math.cos(spin), math.sin(spin), 0.0])
        x = np.array([0.0, 0.0, -1.0])
        return np.column_stack([x, y, np.cross(x, y)])

    for spin in (0.0, 0.3, 1.2, -2.0, math.pi):
        rot = looking_down(spin)
        for image in (0.0, 0.2, -0.5, 1.0):
            # 영상의 가로 방향(u)은 링크의 -y다. 영상에서 image만큼 돈 변은 차체에서 (spin + pi) ∓ image 방향에 놓인다
            got = edge_yaw_in_base(image, rot)
            du, dv = math.cos(image), math.sin(image)
            base = rot @ np.array([0.0, -du, -dv])
            want = math.atan2(base[1], base[0])
            assert abs(math.remainder(got - want, math.pi / 2)) < 1e-9
            assert -math.pi / 4 - 1e-9 < got <= math.pi / 4 + 1e-9
    # 변이 차체의 앞 방향과 나란하면 0
    assert edge_yaw_in_base(0.0, looking_down(math.pi / 2)) == pytest.approx(0.0, abs=1e-9)


def test_mask_edge_angle_of_a_rotated_square():
    import math
    from ts_perception.box_detector import fold_quarter, mask_edge_angle
    cv2 = pytest.importorskip('cv2')
    canvas = np.zeros((200, 200), np.uint8)
    for degrees in (0, 15, 30, -20):
        canvas[:] = 0
        box = cv2.boxPoints(((100, 100), (80, 80), degrees)).astype(np.int32)
        cv2.fillPoly(canvas, [box], 1)
        got = math.degrees(fold_quarter(mask_edge_angle(canvas.astype(bool))))
        assert got == pytest.approx(math.degrees(fold_quarter(math.radians(degrees))), abs=1.5), degrees
    assert mask_edge_angle(np.zeros((10, 10), bool)) is None
