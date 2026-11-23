"""정답 상자 계산의 단위 시험. 가제보 없이 돈다: 깊이 영상을 손으로 만들어 넣는다."""
import math

import numpy as np
import pytest

from ts_perception import labeling as L

W, H = 320, 240
FX = L.focal_length(W, 1.25)
K = (FX, FX, W / 2, H / 2)
EYE = np.eye(3)


def wall(distance=2.0):
    return np.full((H, W), distance)


def test_focal_length_matches_the_robot_camera():
    assert FX == pytest.approx(221.765, abs=0.01)


def test_rotation_and_quaternion_agree():
    for rpy in [(0, 0, 0), (0.1, -0.4, 2.0), (0, 0.7, -1.2), (-0.3, 0.2, 3.1)]:
        assert np.allclose(L.rotation(*rpy), L.quaternion_rotation(*L.rpy_quaternion(*rpy)), atol=1e-9)
    assert np.allclose(L.rotation(0, 0, math.pi / 2) @ [1, 0, 0], [0, 1, 0], atol=1e-9)
    assert np.allclose(L.rotation(0, math.pi / 2, 0) @ [1, 0, 0], [0, 0, -1], atol=1e-9)      # pitch 양수 = 아래를 본다


def test_look_at_points_the_camera_forward_axis_at_the_target():
    camera, target = (1.0, 2.0, 1.5), (4.0, -1.0, 0.2)
    pitch, yaw = L.look_at(camera, target)
    forward = L.rotation(0, pitch, yaw) @ [1, 0, 0]
    direction = np.subtract(target, camera)
    assert np.allclose(forward, direction / np.linalg.norm(direction), atol=1e-9)
    assert pitch > 0


def test_pixel_points_use_x_forward_y_left_z_up():
    points, valid = L.pixel_points(wall(2.0), *K)
    assert valid.all() and np.allclose(points[..., 0], 2.0)
    assert points[120, 0, 1] > 0 and points[120, W - 1, 1] < 0      # 영상의 왼쪽이 +y
    assert points[0, 160, 2] > 0 and points[H - 1, 160, 2] < 0      # 영상의 위쪽이 +z
    assert abs(points[120, 160, 1]) < 0.01 and abs(points[120, 160, 2]) < 0.01


def test_invalid_depth_is_never_labelled():
    depth = wall(2.0)
    depth[:, :100] = np.inf
    depth[:50, :] = 0.0
    points, valid = L.pixel_points(depth, *K)
    mask = L.object_mask(points, valid, (0, 0, 0), EYE, (2, 0, 0), EYE, (-5, -5, -5), (5, 5, 5))
    assert not mask[:, :100].any() and not mask[:50, :].any() and mask[100, 200]


def test_box_in_front_gives_the_expected_rectangle():
    """2 m 앞의 0.4 m 상자(앞면이 2 m 벽과 같은 깊이): 화소 크기는 fx·0.4/2."""
    points, valid = L.pixel_points(wall(2.0), *K)
    mask = L.object_mask(points, valid, (0, 0, 0), EYE, (2.1, 0, 0), EYE, (-0.2, -0.2, -0.2), (0.2, 0.2, 0.2), margin=0.0)
    u0, v0, u1, v1 = L.mask_box(mask)
    half = FX * 0.2 / 2.0
    assert (u0, u1) == pytest.approx((160 - half, 160 + half), abs=1.01)
    assert (v0, v1) == pytest.approx((120 - half, 120 + half), abs=1.01)


def test_occluder_removes_the_hidden_part():
    """상자의 오른쪽 절반을 더 가까운 물체가 가리면 정답 상자도 왼쪽 절반만 남는다."""
    depth = wall(2.0)
    depth[:, 160:] = 1.0
    points, valid = L.pixel_points(depth, *K)
    mask = L.object_mask(points, valid, (0, 0, 0), EYE, (2.1, 0, 0), EYE, (-0.2, -0.2, -0.2), (0.2, 0.2, 0.2), margin=0.0)
    u0, _, u1, _ = L.mask_box(mask)
    assert u1 == 160 and u0 == pytest.approx(160 - FX * 0.1, abs=1.01)


def test_camera_pose_and_object_rotation_are_applied():
    points, valid = L.pixel_points(wall(3.0), *K)
    camera_xyz, camera_rot = (5.0, -2.0, 1.0), L.rotation(0, 0, math.pi / 2)          # +y 쪽을 본다
    seen = L.object_mask(points, valid, camera_xyz, camera_rot, (5.0, 1.1, 1.0), L.rotation(0, 0, 0.6),
                         (-0.3, -0.3, -0.3), (0.3, 0.3, 0.3))
    assert seen[120, 160]
    behind = L.object_mask(points, valid, camera_xyz, camera_rot, (5.0, -5.0, 1.0), EYE, (-0.3,) * 3, (0.3,) * 3)
    assert not behind.any()


def test_floor_under_a_box_is_left_out_when_the_bottom_is_raised():
    """아래를 보는 카메라가 바닥(z=0)을 본다. 상자 아랫면을 2 cm 띄워 두면 바닥 화소는 정답에 들지 않는다."""
    camera_xyz, camera_rot = (0.0, 0.0, 2.0), L.rotation(0, math.pi / 2, 0)            # 똑바로 아래
    points, valid = L.pixel_points(wall(2.0), *K)                                      # 2 m 아래의 바닥만 보인다
    low, high = (-0.2, -0.2, 0.02), (0.2, 0.2, 0.4)
    assert not L.object_mask(points, valid, camera_xyz, camera_rot, (0, 0, 0), EYE, low, high).any()
    assert L.object_mask(points, valid, camera_xyz, camera_rot, (0, 0, 0), EYE, (-0.2, -0.2, 0.0), high).any()


def test_projected_box_is_the_unoccluded_size():
    full = L.projected_box((0, 0, 0), EYE, (2.2, 0, 0), None, (-0.2,) * 3, (0.2,) * 3, K, W, H)
    half = FX * 0.2 / 2.0                                  # 가까운 면(2 m)이 가장 크게 비친다
    assert full == pytest.approx((160 - half, 120 - half, 160 + half, 120 + half), abs=0.01)
    assert L.projected_box((0, 0, 0), EYE, (0.1, 0, 0), None, (-0.2,) * 3, (0.2,) * 3, K, W, H) is None


def test_mostly_hidden_objects_are_dropped_when_a_minimum_is_given():
    """상자의 오른쪽 85%를 가리면: 최소 보임 비율을 주지 않으면 정답이 남고, 0.3을 주면 빠진다."""
    depth = wall(2.0)
    edge = int(160 - FX * 0.1 + 0.3 * FX * 0.1)
    depth[:, edge:] = 1.0
    thing = (0, (2.1, 0.0, 0.0), None, (-0.2,) * 3, (0.2,) * 3)
    assert len(L.label_scene(depth, K, ((0, 0, 0), EYE), [thing])[0]) == 1
    assert L.label_scene(depth, K, ((0, 0, 0), EYE), [thing + (0.3,)])[0] == []
    assert len(L.label_scene(wall(2.0), K, ((0, 0, 0), EYE), [thing + (0.3,)])[0]) == 1


def test_small_masks_are_dropped():
    mask = np.zeros((H, W), bool)
    mask[10:14, 10:14] = True
    assert L.mask_box(mask) is None                       # 16화소
    mask[10:13, 10:60] = True
    assert L.mask_box(mask) is None                       # 넓지만 높이가 4화소
    mask[10:20, 10:60] = True
    assert L.mask_box(mask) == (10, 10, 60, 20)


def test_yolo_line_is_normalised():
    assert L.yolo_line(2, (80, 60, 240, 180), W, H) == '2 0.500000 0.500000 0.500000 0.500000'


def test_label_scene_returns_one_line_per_visible_object():
    objects = [(0, (2.1, 0.0, 0.0), EYE, (-0.2,) * 3, (0.2,) * 3),
               (2, (2.1, 0.0, 0.0), EYE, (-0.01,) * 3, (0.01,) * 3),       # 너무 작다
               (1, (-3.0, 0.0, 0.0), EYE, (-0.5,) * 3, (0.5,) * 3)]        # 카메라 뒤
    lines, boxes = L.label_scene(wall(2.0), K, ((0, 0, 0), EYE), objects)
    assert len(lines) == 1 and lines[0].startswith('0 0.5') and boxes[0][0] == 0
