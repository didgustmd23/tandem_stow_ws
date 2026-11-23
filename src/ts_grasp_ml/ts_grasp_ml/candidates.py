"""집기 후보 묶음: 인식한 상자 하나를 집는 방법들과 그 성공 확률(설계 7.13절의 "후보 공개"). ROS에 기대지 않는다.

후보는 둘이다.
  fixed    조작 서버가 지금 쓰는 방식 그대로: 집게를 고정된 방향으로 내린다. 실행할 수 있는 유일한 후보다.
  aligned  집게를 상자의 변에 맞춰 돌려서 내린다. 조작 서버는 아직 이렇게 집지 못한다(실행 불가, 의견으로만 쓰인다).
           상자가 집게 방향에서 5도 넘게 돌아가 있을 때만 낸다(그보다 작으면 fixed와 같은 집기다).

aligned의 성공 확률은 가정이다. 모델은 고정 방향으로 집은 기록으로만 학습했다. "집게를 상자에 맞춰 돌린 집기"는
"돌아가 있지 않은 같은 상자를 고정 방향으로 집는 것"과 같다고 보고, 각도를 0으로, 집게 축 방향의 크기를 상자의
변 길이로 바꾼 특징을 모델에 넣는다. 실제로 그렇게 집어서 확인한 적이 없다.

장면 revision: 인식된 상자의 자리나 모양이 눈에 띄게 달라지면 1 는다. 후보 선호 제안은 근거로 든 revision이
지금 것과 같을 때만 받아들여진다(상자가 바뀐 뒤에 도착한 의견을 걸러 낸다).
"""
from ts_grasp_ml.features import FEATURES, grasp_features

ALIGN_MIN_DEG = 5.0          # 이보다 덜 돌아간 상자에는 aligned 후보를 내지 않는다
MOVE_M, SHAPE_M, TURN_DEG = 0.010, 0.006, 4.0     # 이만큼 달라지면 다른 장면으로 본다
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
        turned = dict(values, angle=0.0, size_u=values['rect_long'], size_v=values['rect_short'])
        out.append(('aligned', values['angle'], False, 0.5, [turned[name] for name in FEATURES]))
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

    @staticmethod
    def signature(info):
        cx, cy, _ = info['center']
        short, long = info['rect']
        return cx, cy, info['height'], short, long, info['angle']

    def update(self, info, now):
        """새 인식 결과를 넣고 지금의 장면 revision을 돌려준다. 모양 정보가 없으면 None."""
        try:
            new = self.signature(info)
        except (KeyError, TypeError, ValueError):
            return None
        old = self.reference
        changed = (old is None or self.seen is None or now - self.seen > GONE_S
                   or abs(new[0] - old[0]) > MOVE_M or abs(new[1] - old[1]) > MOVE_M
                   or any(abs(new[i] - old[i]) > SHAPE_M for i in (2, 3, 4)) or abs(new[5] - old[5]) > TURN_DEG)
        if changed:
            self.revision += 1
            self.reference = new
        self.seen = now
        return self.revision
