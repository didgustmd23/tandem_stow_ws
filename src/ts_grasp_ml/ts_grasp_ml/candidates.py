"""집기 후보 묶음: 인식한 상자 하나를 집는 방법들과 그 성공 확률(설계 7.13절의 "후보 공개"). ROS에 기대지 않는다.

후보는 둘이다.
  fixed    집게를 고정된 방향으로 내린다. 조작 서버의 기본 방식이다(의견이 없으면 이것으로 집는다).
  aligned  집게를 상자의 변에 맞춰 돌려서 내린다. 조작 서버는 Goal에 이 후보의 선호가 실려 왔을 때만 이렇게 집는다.
           상자가 집게 방향에서 5도 넘게 돌아가 있을 때만 낸다(그보다 작으면 fixed와 같은 집기다).
           인식 결과에 상자의 방향(yaw)이 없으면(옛 인식 노드) 실행할 수 없는 후보로 낸다.

aligned의 성공 확률: 집게에서 본 상자로 바꾼 특징(각도 0, 집게 축 방향의 크기 = 변 길이, turn = 돌린 각)을 모델에
넣는다(features.turned_features). 모델은 두 방식으로 실제로 집은 기록으로 학습했다(log/grasps_v2.csv).

안정 구간: 인식 결과가 STABLE_S 동안 흔들리지 않았을 때만 후보 묶음을 낸다. 팔이 움직이는 동안에는 카메라가 보는
각도와 거리가 바뀌어 인식된 자리·크기가 프레임마다 달라진다. 운송 시나리오에 붙여 돌렸을 때 그런 결과로 장면
revision이 0.25초마다 올라(한 번의 실행에 571번) 조작 로봇 Agent가 1분에 15건을 제안했고, 접수 빈도 제한에 걸려
격리됐다. 성공 확률 모델도 팔이 관찰 자세에 멈춰 있을 때의 인식 결과로 학습한 것이다.

관찰 거리: 카메라에서 받침면까지의 거리(인식 결과의 plane)가 관찰 자세의 것(OBSERVE_PLANE_M 안팎)일 때만 후보를 낸다.
팔을 접고 서 있을 때도 카메라는 작업대를 내려다보는데(받침면까지 0.82 m), 그때의 인식 결과는 멈춰 있어서 안정 구간을
통과한다. 그러나 성공 확률 모델은 관찰 자세에서 본 결과로만 학습했다. 운송 시나리오에서 그런 시야의 결과로 "집기 어려움"
보류와 "fixed 선호"가 번갈아 나갔다.

장면 revision: 안정된 인식 결과의 자리나 모양이 눈에 띄게 달라지면 1 는다. 후보 선호 제안은 근거로 든 revision이
지금 것과 같을 때만 받아들여진다(상자가 바뀐 뒤에 도착한 의견을 걸러 낸다).
"""
import math

from ts_grasp_ml.features import FEATURES, grasp_features, turned_features

ALIGN_MIN_DEG = 5.0          # 이보다 덜 돌아간 상자에는 aligned 후보를 내지 않는다
MOVE_M, SHAPE_M, TURN_DEG = 0.010, 0.006, 4.0     # 이만큼 달라지면 다른 장면으로 본다
STABLE_S = 1.0               # 인식 결과가 이 시간 동안 위 범위 안에서 머물러야 후보를 낸다
# 관찰 자세에서 카메라와 받침면의 거리(m)와 허용 폭. 조작 서버의 observe_height(0.50)에서 본 값이 0.50 안팎이다
OBSERVE_PLANE_M, OBSERVE_PLANE_TOLERANCE_M = 0.50, 0.06


# 집을 곳: 인식된 상자의 중심이 예상 지점(작업대의 집는 자리)에서 이 거리(m) 안일 때만 후보를 낸다.
# 적재함에 상자를 넣거나 꺼낼 때도 카메라가 아래를 보고, 적재함 바닥까지의 거리가 관찰 거리와 비슷해(약 0.50 m) 위의
# 조건을 통과했다. 운송 시나리오에서 적재함 속 상자로 후보를 내 모델이 확률 0을 냈고, "집기 어려움" 보류가 두 번 나갔다.
# 학습 자료의 자리는 예상 지점에서 앞뒤 -7~+2 cm, 좌우 ±8 cm다(가장 먼 것이 약 0.11 m)
PICK_RADIUS_M = 0.15


def near_pick_spot(info, expected_xy, radius=PICK_RADIUS_M):
    """이 인식 결과의 상자가 집을 곳에 있는가. 중심이 없으면 아니다."""
    center = info.get('center')
    if not isinstance(center, tuple) or len(center) < 2:
        return False
    return math.hypot(center[0] - expected_xy[0], center[1] - expected_xy[1]) <= radius


def at_observation_pose(info, plane=OBSERVE_PLANE_M, tolerance=OBSERVE_PLANE_TOLERANCE_M):
    """이 인식 결과가 관찰 자세에서 본 것인가(받침면까지의 거리로 판단). plane 값이 없으면 아니다."""
    value = info.get('plane')
    return isinstance(value, float) and abs(value - plane) <= tolerance
# 인식이 이만큼 끊겼다가 다시 오면 다른 장면으로 본다. 2초로 두었을 때는 같은 상자인데 인식 결과가 2.7초 늦게 온 것만으로
# 장면 revision이 올라 같은 상자에 제안이 두 번 나갔다(부하가 있을 때의 지연). 지연과 구분되도록 넉넉히 잡는다
GONE_S = 5.0


def candidate_rows(info, expected_xy, approach_height=0.0):
    """인식 결과 → [(후보 ID, 집게를 돌리는 각(도), 실행 가능, 규칙 점수, 특징 값 목록)]. 특징을 만들 수 없으면 빈 목록."""
    row = grasp_features(info, expected_xy, approach_height)
    if row is None:
        return []
    out = [('fixed', 0.0, True, 1.0, row)]
    values = dict(zip(FEATURES, row))
    if values['angle'] > ALIGN_MIN_DEG:
        # 돌릴 각: 인식 노드가 낸 상자의 방향(차체 기준, -45~45도). 없으면 크기만 알고 어느 쪽으로 돌릴지는 모른다
        yaw = info.get('yaw')
        known = isinstance(yaw, float)
        turn = yaw if known else values['angle']
        out.append(('aligned', turn, known, 0.5, turned_features(row, turn)))
    return out


def build_set(info, expected_xy, approach_height, model):
    """후보 목록 [dict(candidate_id, grasp_yaw_deg, executable, rule_score, success_probability, source)]와 기본 순위.
    model이 없으면 확률은 -1이다."""
    candidates = []
    for candidate_id, yaw, executable, score, row in candidate_rows(info, expected_xy, approach_height):
        probability, source = -1.0, ''
        if model is not None:
            p, source = model.predict(row)
            probability = float(min(max(p, 0.0), 1.0))
        candidates.append(dict(candidate_id=candidate_id, grasp_yaw_deg=float(yaw), executable=executable,
                               rule_score=float(score), success_probability=probability, source=source))
    ranking = [c['candidate_id'] for c in sorted(candidates, key=lambda c: -c['rule_score'])]
    return candidates, ranking


class SceneTracker:
    """인식 결과의 흐름에서 "같은 장면인가"를 판단해 장면 revision을 매긴다."""

    def __init__(self):
        self.revision, self.reference, self.seen = 0, None, None
        self.recent = []                      # 최근 STABLE_S 동안의 (시각, 인식 결과의 요약)
        self.stable = False                   # 가장 최근 인식 결과가 안정 구간 안에 있는가

    @staticmethod
    def signature(info):
        cx, cy, _ = info['center']
        short, long = info['rect']
        return cx, cy, info['height'], short, long, info['angle']

    @staticmethod
    def differs(a, b):
        return (abs(a[0] - b[0]) > MOVE_M or abs(a[1] - b[1]) > MOVE_M
                or any(abs(a[i] - b[i]) > SHAPE_M for i in (2, 3, 4)) or abs(a[5] - b[5]) > TURN_DEG)

    def update(self, info, now):
        """새 인식 결과를 넣고 지금의 장면 revision을 돌려준다. 모양 정보가 없거나 인식 결과가 아직 흔들리고 있으면 None."""
        try:
            new = self.signature(info)
        except (KeyError, TypeError, ValueError):
            return None
        # 안정 구간: 흔들린 뒤로는 기록을 새로 쌓는다. 쌓인 기록이 STABLE_S를 덮어야 안정으로 본다
        if self.recent and (now - self.recent[-1][0] > STABLE_S or self.differs(new, self.recent[0][1])):
            self.recent = []
        self.recent.append((now, new))
        self.stable = now - self.recent[0][0] >= STABLE_S
        if not self.stable:
            return None
        old = self.reference
        changed = old is None or self.seen is None or now - self.seen > GONE_S or self.differs(new, old)
        if changed:
            self.revision += 1
            self.reference = new
        self.seen = now
        return self.revision
