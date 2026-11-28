"""집기 후보 묶음의 단위 시험(시뮬레이션 없이 돈다)."""
from ts_grasp_ml.candidates import (ALIGN_MIN_DEG, GONE_S, STABLE_S, SceneTracker, at_observation_pose, build_set,
                                    candidate_rows)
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
    assert rows[0][2] is True and rows[1][2] is False                      # 방향(yaw)이 없는 인식 결과: 돌릴 쪽을 모른다
    assert rows[1][1] == 22.0
    turned = candidate_rows(parse_info('center=(0.861,-0.012,0.371) height=0.110 size=(0.150,0.146) plane=0.498 '
                                       'rect=(0.110,0.114) angle=22.0 fill=0.97 yaw=-22.0'), (0.85, 0.0))
    assert turned[1][:3] == ('aligned', -22.0, True)                       # 방향을 알면 실행할 수 있고, 돌릴 각은 그 방향이다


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


def test_only_views_from_the_observation_pose_count():
    """팔을 접고 서 있을 때(받침면까지 0.82 m)의 인식 결과에는 후보를 내지 않는다. 모델은 관찰 자세(0.50 m)의 결과로 학습했다."""
    assert at_observation_pose(info())                                   # plane=0.498
    assert not at_observation_pose(parse_info('center=(0.8,0.0,0.3) plane=0.816 height=0.1'))
    assert not at_observation_pose(parse_info('center=(0.8,0.0,0.3) plane=0.300 height=0.1'))       # 내려가는 중
    assert not at_observation_pose(parse_info('center=(0.8,0.0,0.3) height=0.1'))                   # 거리를 모른다
    assert at_observation_pose(parse_info('plane=0.816'), plane=0.80)


def settle(tracker, start, **shape):
    """같은 인식 결과를 0.25초 간격으로 넣어 안정 구간을 채운다. 마지막 답과 그 시각을 돌려준다."""
    t, out = start, None
    while t <= start + STABLE_S + 0.01:
        out = tracker.update(info(**shape), t)
        t += 0.25
    return out, t - 0.25


def test_scene_revision_changes_only_when_the_scene_does():
    t = SceneTracker()
    first, now = settle(t, 0.0)
    assert first == 1
    assert t.update(info(), now + 0.25) == 1
    assert t.update(info(cx=0.864), now + 0.5) == 1            # 3 mm: 인식의 흔들림
    second, now = settle(t, now + 1.0, cx=0.880)               # 다른 자리
    assert second == 2
    third, now = settle(t, now + 0.25, cx=0.880, angle=35.0)   # 돌아갔다
    assert third == 3
    fourth, now = settle(t, now + 0.25, cx=0.880, angle=35.0, short=0.090, long=0.092)       # 다른 상자
    assert fourth == 4
    fifth, now = settle(t, now + GONE_S + 0.1, cx=0.880, angle=35.0, short=0.090, long=0.092)   # 끊겼다가 다시 보임
    assert fifth == 5
    assert t.update(parse_info('height=0.1'), now + 1.0) is None and t.revision == 5


def test_no_candidates_while_the_detection_is_still_moving():
    """팔이 움직이는 동안처럼 인식 결과가 계속 달라지면 후보를 내지 않는다. 멈춘 뒤 STABLE_S가 지나야 낸다."""
    t = SceneTracker()
    for k in range(40):                                        # 10초 동안 0.25초마다 2 cm씩 달라진다
        assert t.update(info(cx=0.80 + 0.02 * k), 0.25 * k) is None
    assert t.revision == 0 and not t.stable
    assert t.update(info(cx=0.90), 10.0) is None               # 멈춘 직후
    assert t.update(info(cx=0.90), 10.0 + STABLE_S / 2) is None
    assert t.update(info(cx=0.90), 10.0 + STABLE_S) == 1 and t.stable
    assert t.update(info(cx=0.95), 10.5 + STABLE_S) is None and not t.stable        # 다시 움직인다
    assert t.revision == 1                                     # 움직이는 동안에는 revision도 오르지 않는다


def test_near_pick_spot_rejects_boxes_away_from_the_pick_station():
    from ts_grasp_ml.candidates import near_pick_spot
    expected = (0.85, 0.0)
    assert near_pick_spot({'center': (0.86, 0.01, 0.42)}, expected)
    assert near_pick_spot({'center': (0.78, -0.08, 0.42)}, expected)          # 학습 자료의 가장 먼 자리 근처
    assert not near_pick_spot({'center': (0.15, 0.78, 0.45)}, expected)       # 적재함 안의 상자
    assert not near_pick_spot({}, expected)
