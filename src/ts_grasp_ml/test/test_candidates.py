"""집기 후보 묶음의 단위 시험(시뮬레이션 없이 돈다)."""
from ts_grasp_ml.candidates import ALIGN_MIN_DEG, GONE_S, SceneTracker, build_set, candidate_rows
from ts_grasp_ml.features import FEATURES, parse_info


def info(angle=22.0, cx=0.861, short=0.110, long=0.114):
    return parse_info(f'center=({cx},-0.012,0.371) height=0.110 size=(0.150,0.146) plane=0.498 pixels=2890 tilt=0.4 '
                      f'rect=({short},{long}) angle={angle} fill=0.97')


class FakeModel:
    """각도가 클수록 성공 확률이 낮다고 답하는 모델."""

    def predict(self, row):
        return 1.0 - dict(zip(FEATURES, row))['angle'] / 45.0, 'fake'


def test_rotated_box_gets_an_aligned_candidate():
    rows = candidate_rows(info(22.0), (0.85, 0.0))
    assert [r[0] for r in rows] == ['fixed', 'aligned']
    fixed, aligned = (dict(zip(FEATURES, r[4])) for r in rows)
    assert fixed['angle'] == 22.0 and aligned['angle'] == 0.0
    assert (aligned['size_u'], aligned['size_v']) == (0.114, 0.110)        # 집게 축 방향의 크기가 상자의 변 길이가 된다
    assert aligned['reach'] == fixed['reach'] and aligned['height'] == fixed['height']
    assert rows[0][2] is True and rows[1][2] is False                      # aligned는 아직 실행할 수 없다
    assert rows[1][1] == 22.0


def test_straight_box_has_only_the_fixed_candidate():
    assert [r[0] for r in candidate_rows(info(ALIGN_MIN_DEG - 1.0), (0.85, 0.0))] == ['fixed']
    assert candidate_rows(parse_info('center=(0.8,0.0,0.3) height=0.1'), (0.85, 0.0)) == []       # 모양 정보가 없다


def test_default_ranking_follows_the_rule_score_not_the_probability():
    """기본 순위는 조작 쪽이 의견 없이 쓰는 순서다: 실행할 수 있는 fixed가 먼저다. 확률이 높은 것은 Agent가 고른다."""
    candidates, ranking = build_set(info(30.0), (0.85, 0.0), 0.0, FakeModel())
    assert ranking == ['fixed', 'aligned']
    by_id = {c['candidate_id']: c for c in candidates}
    assert by_id['aligned']['success_probability'] > by_id['fixed']['success_probability']
    assert by_id['fixed']['source'] == 'fake'


def test_without_a_model_the_probability_is_minus_one():
    candidates, _ = build_set(info(30.0), (0.85, 0.0), 0.0, None)
    assert [c['success_probability'] for c in candidates] == [-1.0, -1.0]


def test_scene_revision_changes_only_when_the_scene_does():
    t = SceneTracker()
    assert t.update(info(), 0.0) == 1
    assert t.update(info(), 0.5) == 1
    assert t.update(info(cx=0.864), 1.0) == 1                  # 3 mm: 인식의 흔들림
    assert t.update(info(cx=0.880), 1.5) == 2                  # 다른 자리
    assert t.update(info(cx=0.880, angle=35.0), 2.0) == 3      # 돌아갔다
    assert t.update(info(cx=0.880, angle=35.0, short=0.090, long=0.092), 2.5) == 4      # 다른 상자
    assert t.update(info(cx=0.880, angle=35.0, short=0.090, long=0.092), 2.5 + GONE_S + 0.1) == 5      # 끊겼다가 다시 보임
    assert t.update(parse_info('height=0.1'), 9.0) is None and t.revision == 5
