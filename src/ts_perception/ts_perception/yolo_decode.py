"""YOLO(ONNX) 추론의 앞뒤 처리. ROS에 기대지 않는다(노드와 평가 스크립트가 함께 쓴다).

모델: Ultralytics YOLO11의 검출 모델을 ONNX로 내보낸 것. 입력은 1×3×H×W(RGB, 0~1), 출력은 1×(4+클래스 수)×N 이고
앞의 4개는 입력 화소 기준의 상자(중심 x, 중심 y, 폭, 높이), 뒤는 클래스별 점수다. 겹친 상자 지우기(NMS)는 여기서 한다.
추론은 onnxruntime으로 한다. 학습 도구(ultralytics, torch)는 실행에 필요 없다.
"""
import time

import cv2
import numpy as np

CLASSES = ['box', 'robot', 'person']
PAD_VALUE = 114


def letterbox(image, size):
    """영상(H×W×3, RGB)을 비율을 지켜 size=(높이, 폭)에 맞추고 남는 곳을 채운다.
    (입력 텐서 1×3×h×w float32, 배율, 왼쪽 여백, 위쪽 여백)을 돌려준다."""
    h, w = image.shape[:2]
    scale = min(size[0] / h, size[1] / w)
    nh, nw = int(round(h * scale)), int(round(w * scale))
    resized = image if (nh, nw) == (h, w) else cv2.resize(image, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, left = (size[0] - nh) // 2, (size[1] - nw) // 2
    canvas = np.full((size[0], size[1], 3), PAD_VALUE, np.uint8)
    canvas[top:top + nh, left:left + nw] = resized
    blob = np.ascontiguousarray(canvas.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
    return blob, scale, left, top


def iou_one_to_many(box, boxes):
    x0, y0 = np.maximum(box[0], boxes[:, 0]), np.maximum(box[1], boxes[:, 1])
    x1, y1 = np.minimum(box[2], boxes[:, 2]), np.minimum(box[3], boxes[:, 3])
    inter = np.clip(x1 - x0, 0, None) * np.clip(y1 - y0, 0, None)
    area = (box[2] - box[0]) * (box[3] - box[1]) + (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1]) - inter
    return inter / np.maximum(area, 1e-9)


def nms(boxes, scores, iou):
    """점수 높은 것부터 남기고, 그것과 iou 넘게 겹치는 것을 지운다. 남긴 것의 번호 목록."""
    order, keep = np.argsort(-scores), []
    while len(order):
        i = order[0]
        keep.append(int(i))
        if len(order) == 1:
            break
        rest = order[1:]
        order = rest[iou_one_to_many(boxes[i], boxes[rest]) <= iou]
    return keep


def decode(output, scale, left, top, width, height, conf=0.35, iou=0.5, max_det=100):
    """모델 출력 → [(클래스 번호, 점수, u0, v0, u1, v1)], 원래 영상의 화소 좌표. 점수 높은 순."""
    out = np.asarray(output)
    if out.ndim == 3:
        out = out[0]
    if out.shape[0] < out.shape[1]:                   # (4+클래스, N) → (N, 4+클래스)
        out = out.T
    scores = out[:, 4:]
    class_ids = scores.argmax(axis=1)
    best = scores[np.arange(len(out)), class_ids]
    keep = best >= conf
    out, class_ids, best = out[keep], class_ids[keep], best[keep]
    if not len(out):
        return []
    cx, cy, w, h = out[:, 0], out[:, 1], out[:, 2], out[:, 3]
    boxes = np.stack([(cx - w / 2 - left) / scale, (cy - h / 2 - top) / scale,
                      (cx + w / 2 - left) / scale, (cy + h / 2 - top) / scale], axis=1)
    boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, width)
    boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, height)
    found = []
    for c in np.unique(class_ids):                    # 같은 클래스끼리만 겹침을 지운다
        idx = np.nonzero(class_ids == c)[0]
        for k in nms(boxes[idx], best[idx], iou):
            i = idx[k]
            if boxes[i, 2] - boxes[i, 0] >= 1 and boxes[i, 3] - boxes[i, 1] >= 1:
                found.append((int(c), float(best[i]), *(float(v) for v in boxes[i])))
    found.sort(key=lambda d: -d[1])
    return found[:max_det]


def box_point(depth, box, fx, fy, cx, cy, shrink=0.5):
    """검출 상자 가운데(가로·세로 shrink 비율)의 깊이 중앙값으로 물체까지의 3D 점을 구한다.
    카메라 광학 좌표(x 오른쪽, y 아래, z 앞, m). 유효한 깊이가 없으면 None."""
    u0, v0, u1, v1 = box
    du, dv = (u1 - u0) * (1 - shrink) / 2, (v1 - v0) * (1 - shrink) / 2
    a, b = int(max(v0 + dv, 0)), int(min(v1 - dv, depth.shape[0]))
    c, d = int(max(u0 + du, 0)), int(min(u1 - du, depth.shape[1]))
    patch = depth[a:max(b, a + 1), c:max(d, c + 1)]
    good = patch[np.isfinite(patch) & (patch > 0.0)]
    if not good.size:
        return None
    z = float(np.median(good))
    u, v = (u0 + u1) / 2, (v0 + v1) / 2
    return (u - cx) / fx * z, (v - cy) / fy * z, z


class Detector:
    """ONNX 모델 하나. detect(RGB 영상) → 검출 목록."""

    def __init__(self, model_path, conf=0.35, iou=0.5, threads=2):
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        self.session = ort.InferenceSession(model_path, sess_options=options, providers=['CPUExecutionProvider'])
        inp = self.session.get_inputs()[0]
        self.input_name = inp.name
        self.size = tuple(int(v) if isinstance(v, int) else 320 for v in inp.shape[2:4])
        self.conf, self.iou = conf, iou
        self.last_seconds = 0.0

    def detect(self, image, conf=None):
        t0 = time.perf_counter()
        blob, scale, left, top = letterbox(image, self.size)
        output = self.session.run(None, {self.input_name: blob})[0]
        found = decode(output, scale, left, top, image.shape[1], image.shape[0],
                       self.conf if conf is None else conf, self.iou)
        self.last_seconds = time.perf_counter() - t0
        return found


# ── 평가 ────────────────────────────────────────────────────────────────
def average_precision(scored, positives):
    """scored = [(점수, 맞았는가)], positives = 정답 개수. 정밀도-재현율 곡선 아래 넓이(모든 점 보간)."""
    if positives == 0:
        return float('nan')
    scored = sorted(scored, key=lambda s: -s[0])
    hit = np.cumsum([1.0 if ok else 0.0 for _, ok in scored])
    miss = np.cumsum([0.0 if ok else 1.0 for _, ok in scored])
    recall = np.concatenate([[0.0], hit / positives, [1.0]]) if len(scored) else np.array([0.0, 1.0])
    precision = np.concatenate([[1.0], hit / np.maximum(hit + miss, 1e-9), [0.0]]) if len(scored) else np.array([1.0, 0.0])
    precision = np.maximum.accumulate(precision[::-1])[::-1]
    steps = np.nonzero(recall[1:] != recall[:-1])[0]
    return float(np.sum((recall[steps + 1] - recall[steps]) * precision[steps + 1]))


def match(found, truth, threshold):
    """한 영상, 한 클래스. found = [(점수, 상자)], truth = [상자]. [(점수, 맞았는가)]를 돌려준다.
    점수 높은 검출부터 아직 쓰이지 않은 정답 가운데 가장 많이 겹치는 것과 짝짓는다."""
    out, used = [], set()
    boxes = np.array(truth, float).reshape(-1, 4)
    for score, box in sorted(found, key=lambda f: -f[0]):
        ok = False
        if len(boxes):
            overlap = iou_one_to_many(np.asarray(box, float), boxes)
            for j in np.argsort(-overlap):
                if overlap[j] < threshold:
                    break
                if int(j) not in used:
                    used.add(int(j))
                    ok = True
                    break
        out.append((score, ok))
    return out
