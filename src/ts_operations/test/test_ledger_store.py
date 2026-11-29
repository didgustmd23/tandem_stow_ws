"""영속 원장(ledger_store.py)과 보류의 되살리기(holds.py)."""
import json

import pytest

from ts_operations import holds as hb
from ts_operations import ledger_store as ls


def test_derive_is_deterministic_and_distinct():
    a = ls.derive('root-task-0001-g1', 'LOAD/PICK', 'PICK', 1)
    assert a == ls.derive('root-task-0001-g1', 'LOAD/PICK', 'PICK', 1)       # 같은 단계의 같은 시도는 같은 ID
    assert a.startswith('ex-') and len(a) == 23
    others = {ls.derive('root-task-0001-g1', 'LOAD/PICK', 'PICK', 2),        # 새 시도
              ls.derive('root-task-0001-g1', 'UNLOAD/PICK', 'PICK', 1),      # 다른 단계
              ls.derive('root-task-0001-g2', 'LOAD/PICK', 'PICK', 1),        # 다른 배정
              ls.derive('root-task-0001-g1', 'LOAD/PICK', 'PLACE', 1)}
    assert a not in others and len(others) == 4


def test_executions_attempts_and_open():
    ex = ls.Executions()
    r1 = ex.begin('root-a', 'LOAD/PICK', 'PICK', 'robot_1', 'task-0001', wall=1.0)
    r2 = ex.begin('root-a', 'LOAD/PICK', 'PICK', 'robot_1', 'task-0001', wall=2.0)
    assert (r1['attempt'], r2['attempt']) == (1, 2) and r1['execution_id'] != r2['execution_id']
    ex.accepted(r1['execution_id'], 'abcd')
    ex.finish(r1['execution_id'], 'DONE', '상태 4', 3.0)
    assert [r['execution_id'] for r in ex.open()] == [r2['execution_id']]
    # 되살린 뒤에도 시도 번호가 이어진다(같은 ID를 다시 만들지 않는다)
    back = ls.Executions(**json.loads(json.dumps(ex.to_dict())))
    r3 = back.begin('root-a', 'LOAD/PICK', 'PICK', 'robot_1', 'task-0001', wall=4.0)
    assert r3['attempt'] == 3 and back.records[r1['execution_id']]['goal_uuid'] == 'abcd'


def test_save_load_roundtrip_and_atomic(tmp_path):
    path = str(tmp_path / 'state.json')
    assert ls.load(path) is None
    ls.save(path, dict(tasks={'task-0001': {'state': 3}}))
    assert ls.load(path)['tasks'] == {'task-0001': {'state': 3}}
    assert not (tmp_path / 'state.json.tmp').exists()
    (tmp_path / 'bad.json').write_text('{"tasks": ')
    with pytest.raises(ValueError):
        ls.load(str(tmp_path / 'bad.json'))                                 # 깨진 파일을 추측해서 되살리지 않는다
    (tmp_path / 'old.json').write_text('{"version": 0}')
    with pytest.raises(ValueError):
        ls.load(str(tmp_path / 'old.json'))


def test_in_flight():
    home = {'robot_1': True, 'robot_2': True}
    assert ls.in_flight({}, {}, False, [], home) == (False, [])
    assert ls.in_flight({}, {0: 'box_1'}, False, [], home)[0]
    assert ls.in_flight({}, {}, True, [], home)[0]
    rec = dict(step_key='LOAD/PICK', robot='robot_1', execution_id='ex-1')
    busy, why = ls.in_flight({}, {}, False, [rec], home)
    assert busy and 'LOAD/PICK' in why[0]
    assert ls.in_flight({}, {}, False, [], {'robot_1': None, 'robot_2': True})[0]       # 위치 모름
    assert ls.in_flight({}, {}, False, [], {'robot_1': True, 'robot_2': False})[0]      # 입고 쪽 밖


def test_holdbook_roundtrip_keeps_isolation_and_rechecks_active():
    book = hb.HoldBook()
    stopped, idle = {'robot_1': True, 'robot_2': True}, {'robot_1': False, 'robot_2': False}
    failed = book.create('LOAD_LOST', 'D_RULE', 0.0, team_id='team_1', robots=['robot_1', 'robot_2'], objects=['box_1'],
                         terminal_cause='RECOVERY_UNSUPPORTED')
    for t in (1.0, 2.0, 3.0):
        book.step(failed, t, stopped, idle)
    book.failure_event(failed, 'RECOVERY_UNSUPPORTED', 4.0)
    active = book.create('OPERATOR_HOLD', 'OPERATOR', 5.0, team_id='team_2', robots=['robot_3'], auto=False)
    book.step(active, 6.0, {'robot_3': True}, {'robot_3': False})
    assert active['state'] == hb.HELD
    back = hb.HoldBook.from_dict(json.loads(json.dumps(book.to_dict())), now=100.0)
    assert back.holds[failed['hold_id']]['state'] == hb.FAILED
    assert back.isolated()[0] == {'robot_1', 'robot_2'} and back.isolated()[2] == {'box_1'}   # 격리는 그대로
    restored = back.holds[active['hold_id']]
    assert restored['state'] == hb.PENDING and restored['stop_state'] == hb.STOP_UNKNOWN       # 정지를 다시 확인한다
    assert len(back.failures) == 1
    nxt = back.create('LOAD_UNKNOWN', 'D_RULE', 101.0, robots=['robot_1'])
    assert nxt['hold_id'] == 'hold-0003'                                    # 번호가 겹치지 않는다
