"""등록 지점 revision·지도 버전(E-32)과 그에 따른 계획·제안 검증의 단위 시험. ROS 없이 돈다."""
import copy
import os

import pytest
import yaml

from ts_operations import locations as loc
from ts_operations.plan_validator import SLOT_FREE, rule_plan, validate
from ts_operations.proposal_validator import ACTION_IDS, validate_proposal

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
LAYOUT_PATH = os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')


@pytest.fixture
def layout():
    with open(LAYOUT_PATH) as f:
        return yaml.safe_load(f)


def first_team(layout):
    team_id = sorted(layout['teams'])[0]
    return team_id, layout['teams'][team_id]


# ── 지점 장부 ───────────────────────────────────────────────────────────
def test_book_adds_every_location_once_and_keeps_revision_when_unchanged(layout):
    book = loc.LocationBook()
    added = book.apply(layout)
    assert added and all(c['change'] == 'ADDED' and c['revision'] == 1 for c in added)
    team_id, team = first_team(layout)
    rack = team['slots'][0]
    assert book.active(team['dock']) and book.active(rack) and book.active(loc.slot_ids(rack)[0])
    assert book.apply(copy.deepcopy(layout)) == []             # 같은 배치: 아무것도 오르지 않는다
    again = loc.LocationBook(book.to_dict())                     # 상태 파일에서 되살려도 revision이 이어진다
    assert again.apply(layout) == [] and again.revision(rack) == 1


def test_moving_a_rack_bumps_the_rack_and_its_slots(layout):
    book = loc.LocationBook()
    book.apply(layout)
    team_id, team = first_team(layout)
    rack = team['slots'][0]
    moved = copy.deepcopy(layout)
    moved['slots'][rack]['y'] += 0.25
    changes = book.apply(moved)
    assert {c['location_id'] for c in changes} == {rack, *loc.slot_ids(rack)}
    assert all(c['change'] == 'MOVED' and c['revision'] == 2 for c in changes)
    assert book.revision(team['dock']) == 1                    # 다른 지점은 그대로


def test_tiny_float_noise_does_not_bump(layout):
    book = loc.LocationBook()
    book.apply(layout)
    rack = first_team(layout)[1]['slots'][0]
    noisy = copy.deepcopy(layout)
    noisy['slots'][rack]['y'] += 1e-6
    assert book.apply(noisy) == []


def test_deactivating_a_rack_deactivates_its_slots_and_reactivation_bumps_again(layout):
    book = loc.LocationBook()
    book.apply(layout)
    rack = first_team(layout)[1]['slots'][0]
    off = copy.deepcopy(layout)
    off['inactive_locations'] = [rack]
    changes = book.apply(off)
    assert {c['location_id'] for c in changes} == {rack, *loc.slot_ids(rack)}
    assert all(c['change'] == 'DEACTIVATED' and not book.active(c['location_id']) for c in changes)
    back = book.apply(layout)
    assert all(c['change'] == 'ACTIVATED' and c['revision'] == 3 for c in back)


def test_layout_problems_reject_removal_team_change_corridor_change_and_unknown_ids(layout):
    assert loc.layout_problems(layout, copy.deepcopy(layout)) == []
    team_id, team = first_team(layout)
    removed = copy.deepcopy(layout)
    removed['teams'][team_id]['slots'] = team['slots'][1:]
    removed_rack = team['slots'][0]
    if not any(removed_rack in t['slots'] for t in removed['teams'].values()):
        assert any('지점 삭제' in p for p in loc.layout_problems(layout, removed))
    swapped = copy.deepcopy(layout)
    swapped['teams'][team_id]['manipulator'] = 'robot_99'
    assert any('manipulator' in p for p in loc.layout_problems(layout, swapped))
    unknown = copy.deepcopy(layout)
    unknown['inactive_locations'] = ['rack_Z-99']
    assert any('모르는 지점' in p for p in loc.layout_problems(layout, unknown))
    if layout.get('corridors'):
        moved = copy.deepcopy(layout)
        moved['corridors'] = {}
        assert any('통로' in p for p in loc.layout_problems(layout, moved))


# ── 목적지 다시 맞추기 ──────────────────────────────────────────────────
RACKS = ['rack_A', 'rack_B']


def active_except(*off):
    return lambda location: location not in off and loc.rack_of(location) not in off


def test_plan_keeps_valid_reservations():
    current = {'t1': 'rack_A/L2/0', 't2': 'rack_A/L2/1'}
    assert loc.plan_destinations(current, RACKS, active_except(), set()) == current
    assert loc.plan_destinations({}, RACKS, active_except(), set()) == {}


def test_plan_moves_only_the_inactive_slot_within_the_rack():
    current = {'t1': 'rack_A/L2/0', 't2': 'rack_A/L2/1'}
    out = loc.plan_destinations(current, RACKS, active_except('rack_A/L2/1'), set())
    assert out == {'t1': 'rack_A/L2/0', 't2': 'rack_A/L2/2'}


def test_plan_moves_everything_to_another_rack_when_the_rack_is_short():
    current = {'t1': 'rack_A/L2/0', 't2': 'rack_A/L2/1'}
    out = loc.plan_destinations(current, RACKS, active_except('rack_A/L2/1'), {'rack_A/L2/2'})
    assert out == {'t1': 'rack_B/L2/0', 't2': 'rack_B/L2/1'}
    out = loc.plan_destinations(current, RACKS, active_except('rack_A'), set())
    assert set(map(loc.rack_of, out.values())) == {'rack_B'}


def test_plan_with_fixed_rack_stays_there_or_fails():
    current = {'t1': 'rack_A/L2/1'}
    assert loc.plan_destinations(current, RACKS, active_except('rack_A/L2/1'), set(), fixed_rack='rack_A') == {'t1': 'rack_A/L2/0'}
    assert loc.plan_destinations(current, RACKS, active_except('rack_A/L2/1'), {'rack_A/L2/0', 'rack_A/L2/2'},
                                 fixed_rack='rack_A') is None
    assert loc.plan_destinations(current, RACKS, active_except('rack_A', 'rack_B'), set()) is None


# ── 지도 버전 ───────────────────────────────────────────────────────────
def write_map(tmp_path, data=b'P5 1 1 255 x'):
    (tmp_path / 'm.pgm').write_bytes(data)
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
    return str(tmp_path / 'm.yaml')


def test_map_status(tmp_path):
    assert loc.map_status('', {})['ok']
    path = write_map(tmp_path)
    missing = loc.map_status(path, {})
    assert not missing['ok'] and 'map_info.py' in missing['detail']
    with open(loc.info_path(path), 'w') as f:
        yaml.safe_dump(dict(map_revision=2, image_sha256=loc.image_sha256(path)), f)
    assert not loc.map_status(path, dict(surveyed_maps=dict(m=1)))['ok']          # 좌표는 옛 지도에서 확인했다
    good = loc.map_status(path, dict(surveyed_maps=dict(m=2)))
    assert good['ok'] and good['map_revision'] == 2 and good['map_id'] == 'm'
    write_map(tmp_path, b'P5 1 1 255 y')                                          # 채택하지 않은 그림으로 바뀌었다
    assert not loc.map_status(path, dict(surveyed_maps=dict(m=2)))['ok']


# ── 계획 검증 ───────────────────────────────────────────────────────────
def located_snapshot(inactive=(), map_revision=3, map_ok=True):
    racks = ('rack_A-03', 'rack_A-04')
    slots = [dict(location_id=f'{rack}/L2/{i}', team_id='team_1', state=SLOT_FREE, object_id='', task_id='')
             for rack in racks for i in range(3)]
    ids = ['IB-01', *racks, *(s['location_id'] for s in slots)]
    return dict(
        snapshot_id=7, schema_version=1, mode=1, missing_sources=[], corridors=[], slots=slots,
        map_revision=map_revision, map_ok=map_ok,
        locations=[dict(location_id=i, kind=1, team_ids=['team_1'], revision=2, active=i not in inactive
                        and loc.rack_of(i) not in inactive) for i in ids],
        teams=[dict(team_id='team_1', manipulator_id='robot_1', transport_id='robot_2', station_id='IB-01',
                    tray_capacity=3, rack_ids=list(racks), stopped=False)],
        robots=[dict(robot_id='robot_1', team_id='team_1', role='MANIPULATOR', availability='AVAILABLE', fault_reason=''),
                dict(robot_id='robot_2', team_id='team_1', role='TRANSPORTER', availability='AVAILABLE', fault_reason='')],
        tasks=[dict(task_id='task-0001', object_id='box_001', state=1, source_location_id='IB-01',
                    destination_location_id='', team_id='')])


def plan_of(snap):
    plan = rule_plan(snap, 'team_1')
    plan.update(plan_id='plan-1', plan_revision=1, sender_agent_id='agent_central')
    return plan


def test_rule_plan_carries_revisions_and_passes():
    snap = located_snapshot()
    plan = plan_of(snap)
    assert plan['map_revision'] == 3 and all(s['location_revision'] == 2 for s in plan['steps'] if s['location_id'])
    assert validate(plan, snap) == (True, 'OK', '')


def test_rule_plan_skips_inactive_slots_and_racks():
    snap = located_snapshot(inactive=('rack_A-03/L2/0',))
    assert 'rack_A-03/L2/0' not in [s['location_id'] for s in plan_of(snap)['steps']]
    snap = located_snapshot(inactive=('rack_A-03',))
    assert all(not s['location_id'].startswith('rack_A-03') for s in plan_of(snap)['steps'])
    assert rule_plan(located_snapshot(inactive=('IB-01',)), 'team_1') is None
    assert rule_plan(located_snapshot(map_ok=False), 'team_1') is None


def test_stale_location_or_map_revision_is_stale_snapshot():
    snap = located_snapshot()
    plan = plan_of(snap)
    old_map = dict(plan, map_revision=2)
    ok, reason, detail = validate(old_map, snap)
    assert (ok, reason) == (False, 'STALE_SNAPSHOT') and detail.startswith('MAP_REVISION')
    old_slot = copy.deepcopy(plan)
    next(s for s in old_slot['steps'] if s['operation'] == 'UNLOAD_AND_PLACE')['location_revision'] = 1
    ok, reason, detail = validate(old_slot, snap)
    assert (ok, reason) == (False, 'STALE_SNAPSHOT') and detail.startswith('LOCATION_REVISION')


def test_plan_to_an_inactive_slot_fails_precondition():
    snap = located_snapshot()
    plan = plan_of(snap)
    target = next(s for s in plan['steps'] if s['operation'] == 'UNLOAD_AND_PLACE')['location_id']
    off = located_snapshot(inactive=(target,))
    ok, reason, detail = validate(plan, off)
    assert (ok, reason) == (False, 'PRECONDITION_FAILED') and detail == f'LOCATION_INACTIVE:{target}'
    ok, reason, detail = validate(plan, located_snapshot(map_ok=False))
    assert (ok, reason) == (False, 'PRECONDITION_FAILED') and detail.startswith('MAP_MISMATCH')


# ── 지점 이동·대기 제안 ─────────────────────────────────────────────────
MANIP = dict(agent_id='agent_robot_1', robot_id='robot_1', role='MANIPULATOR', team_id='team_1')
TRANS = dict(agent_id='agent_robot_2', robot_id='robot_2', role='TRANSPORTER', team_id='team_1')


def move(kind='MOVE_TO_LOCATION', agent=TRANS, **change):
    p = dict(sender_agent_id=agent['agent_id'], agent_session_id='s', agent_receive_generation=1, proposal_id='prop-1',
             schema_version=1, action=ACTION_IDS[kind], team_id='team_1', target_robot_id=agent['robot_id'],
             task_id='', snapshot_id=7, reason_code='STAGE_NEAR_RACK', evidence_state_ids=[],
             candidate=dict(candidate_set_id='', candidate_id='', scene_revision=0), explanation='',
             location_id='rack_A-04', location_revision=2, map_revision=3)
    p.update(change)
    return p


def test_location_proposals_pass_for_both_roles():
    snap = located_snapshot()
    assert validate_proposal(move(), snap, TRANS) == (True, 'OK', '')
    assert validate_proposal(move('WAIT_AT_LOCATION', MANIP, location_id='IB-01'), snap, MANIP) == (True, 'OK', '')
    assert validate_proposal(move(task_id='task-0001'), snap, TRANS) == (True, 'OK', '')


@pytest.mark.parametrize('change, code, detail', [
    (dict(location_id=''), 'SCHEMA_INVALID', 'MISSING:location_id'),
    (dict(location_revision=1), 'STALE_SNAPSHOT', 'LOCATION_REVISION'),
    (dict(map_revision=2), 'STALE_SNAPSHOT', 'MAP_REVISION'),
    (dict(location_id='rack_B-01'), 'TARGET_OUT_OF_SCOPE', 'UNKNOWN_LOCATION'),
    (dict(location_id='12.0,3.5'), 'TARGET_OUT_OF_SCOPE', 'UNKNOWN_LOCATION'),
])
def test_location_proposal_rejections(change, code, detail):
    ok, reason, why = validate_proposal(move(**change), located_snapshot(), TRANS)
    assert (ok, reason) == (False, code) and why.startswith(detail), why


def test_location_proposal_to_inactive_location_or_with_bad_map():
    ok, reason, why = validate_proposal(move(), located_snapshot(inactive=('rack_A-04',)), TRANS)
    assert (ok, reason, why) == (False, 'PRECONDITION_FAILED', 'LOCATION_INACTIVE:rack_A-04')
    assert validate_proposal(move(), located_snapshot(map_ok=False), TRANS)[:2] == (False, 'PRECONDITION_FAILED')


def test_location_only_on_location_actions():
    p = move('NO_ACTION')
    assert validate_proposal(p, located_snapshot(), TRANS)[:2] == (False, 'SCHEMA_INVALID')
