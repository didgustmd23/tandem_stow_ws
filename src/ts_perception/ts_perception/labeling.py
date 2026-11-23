"""학습 영상의 정답 상자를 가제보의 실제 값으로 만든다(사람이 그리지 않는다).

방법: 깊이 영상의 화소마다 3D 점을 구해 월드 좌표로 옮기고, 그 점이 물체의 3D 상자 안에 있는지 본다.
안에 든 화소들을 감싸는 사각형이 그 물체의 정답 상자다. 다른 물체나 벽에 가려진 부분은 깊이가 달라 저절로 빠진다.
3D 상자는 물체를 넉넉히 감싸면 된다(로봇은 차체와 팔을 한 상자로 본다). 바닥은 상자의 아랫면을 띄워서 뺀다.

좌표: 카메라 링크는 x가 앞, y가 왼쪽, z가 위다(가제보의 카메라는 링크의 +x를 본다). 깊이 영상의 값은 x 방향 거리다.
"""
import math

import numpy as np

CLASSES = ['box', 'robot', 'person']


def rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quaternion_rotation(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_quaternion(roll, pitch, yaw):
    """(x, y, z, w)"""
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def look_at(camera_xyz, target_xyz):
    """카메라(+x가 앞)가 target을 보게 하는 (pitch, yaw). pitch가 양수면 아래를 본다."""
    dx, dy, dz = (t - c for t, c in zip(target_xyz, camera_xyz))
    return -math.atan2(dz, math.hypot(dx, dy)), math.atan2(dy, dx)


def focal_length(width, hfov):
    return width / 2 / math.tan(hfov / 2)


def pixel_points(depth, fx, fy, cx, cy):
    """깊이 영상(H×W, m) → 카메라 링크 좌표의 점(H×W×3)과 유효 화소 마스크."""
    h, w = depth.shape
    u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    valid = np.isfinite(depth) & (depth > 0.0)
    d = np.where(valid, depth, 0.0)
    return np.dstack([d, -(u - cx) / fx * d, -(v - cy) / fy * d]), valid


def object_mask(points, valid, camera_xyz, camera_rot, object_xyz, object_rot, low, high, margin=0.012):
    """3D 상자 안에 든 화소의 마스크. low·high는 물체 좌표에서 상자의 두 꼭짓점(m)이다."""
    world = points @ camera_rot.T + np.asarray(camera_xyz)
    local = (world - np.asarray(object_xyz)) @ object_rot          # R^T (p - t)
    low, high = np.asarray(low) - margin, np.asarray(high) + margin
    return valid & np.all((local >= low) & (local <= high), axis=2)


def mask_box(mask, min_pixels=40, min_side=6):
    """마스크를 감싸는 사각형 (u0, v0, u1, v1), 화소 경계 기준. 너무 작으면 None."""
    rows, cols = np.nonzero(mask)
    if len(rows) < min_pixels:
        return None
    u0, u1, v0, v1 = cols.min(), cols.max() + 1, rows.min(), rows.max() + 1
    if u1 - u0 < min_side or v1 - v0 < min_side:
        return None
    return int(u0), int(v0), int(u1), int(v1)


def yolo_line(class_id, box, width, height):
    """YOLO 정답 한 줄: 클래스, 중심 x·y, 폭, 높이(모두 영상 크기로 나눈 0~1 값)."""
    u0, v0, u1, v1 = box
    return (f'{class_id} {(u0 + u1) / 2 / width:.6f} {(v0 + v1) / 2 / height:.6f} '
            f'{(u1 - u0) / width:.6f} {(v1 - v0) / height:.6f}')


def projected_box(camera_xyz, camera_rot, object_xyz, object_rot, low, high, intrinsics, width, height):
    """3D 상자의 여덟 꼭짓점을 영상에 비춘 사각형(가려짐을 무시한, 다 보였을 때의 크기).
    (u0, v0, u1, v1)을 영상 안으로 잘라서 돌려준다. 꼭짓점이 하나라도 카메라 뒤에 있으면 None(크기를 알 수 없다)."""
    fx, fy, cx, cy = intrinsics
    corners = np.array([[x, y, z] for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2])])
    rot = np.eye(3) if object_rot is None else object_rot
    camera = (corners @ rot.T + np.asarray(object_xyz) - np.asarray(camera_xyz)) @ camera_rot
    if np.any(camera[:, 0] < 0.05):
        return None
    u = cx - fx * camera[:, 1] / camera[:, 0]
    v = cy - fy * camera[:, 2] / camera[:, 0]
    u0, u1 = max(u.min(), 0.0), min(u.max(), float(width))
    v0, v1 = max(v.min(), 0.0), min(v.max(), float(height))
    return (u0, v0, u1, v1) if u1 > u0 and v1 > v0 else (0.0, 0.0, 0.0, 0.0)


def label_scene(depth, intrinsics, camera_pose, objects, margin=0.012, **limits):
    """영상 한 장의 정답. camera_pose = (xyz, rot 행렬),
    objects = [(클래스 번호, xyz, rot 행렬 또는 None(축 정렬), low, high[, 최소 보임 비율]), ...].
    최소 보임 비율: 보이는 부분의 사각형이, 가려지지 않았을 때의 사각형 넓이의 이 비율보다 작으면 정답에서 뺀다
    (틈으로 조금 보이는 물체에 정답을 주지 않으려는 것). 주지 않으면 0.
    (YOLO 줄 목록, 상자 목록 [(클래스 번호, u0, v0, u1, v1)])을 돌려준다."""
    fx, fy, cx, cy = intrinsics
    points, valid = pixel_points(depth, fx, fy, cx, cy)
    camera_xyz, camera_rot = np.asarray(camera_pose[0], float), camera_pose[1]
    world = points @ camera_rot.T + camera_xyz
    h, w = depth.shape
    forward = camera_rot[:, 0]
    lines, boxes = [], []
    for class_id, xyz, rot, low, high, *rest in objects:
        offset = np.asarray(xyz, float) - camera_xyz
        reach = float(np.linalg.norm(np.maximum(np.abs(low), np.abs(high))))
        if offset @ forward < -reach:                  # 통째로 카메라 뒤에 있다
            continue
        local = world - np.asarray(xyz, float)
        if rot is not None:
            local = local @ rot
        mask = valid & np.all((local >= np.asarray(low) - margin) & (local <= np.asarray(high) + margin), axis=2)
        box = mask_box(mask, **limits)
        if not box:
            continue
        if rest and rest[0] > 0:
            full = projected_box(camera_xyz, camera_rot, xyz, rot, low, high, intrinsics, w, h)
            if full is not None:
                area = (full[2] - full[0]) * (full[3] - full[1])
                if (box[2] - box[0]) * (box[3] - box[1]) < rest[0] * area:
                    continue
        lines.append(yolo_line(class_id, box, w, h))
        boxes.append((class_id, *box))
    return lines, boxes
