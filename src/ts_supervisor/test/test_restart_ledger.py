"""재시작 원장(설계 9.8절): 예산, 원자적 기록, 손상·부재 시 거절, 부팅이 바뀐 뒤의 창."""
import json
import os

import pytest

from ts_supervisor.restart_ledger import Ledger, LedgerError, init_main


def clock(mono, wall=1000.0, boot='b1'):
    return dict(boot=boot, mono=mono, wall=wall)


def test_missing_ledger_refuses_without_init(tmp_path):
    with pytest.raises(LedgerError):
        Ledger.open(str(tmp_path / 'l.json'))


def test_init_creates_once_and_keeps_existing(tmp_path):
    path = str(tmp_path / 'l.json')
    assert init_main([path]) == 0
    led = Ledger.open(path)
    assert led.reserve('a', clock(0.0), 3, 600)[0]
    assert init_main([path]) == 0                      # 이미 있으면 그대로 둔다(예산을 되돌리지 않는다)
    assert Ledger.open(path).used('a', clock(1.0), 600) == 1


def test_budget_counts_within_window_and_persists(tmp_path):
    path = str(tmp_path / 'l.json')
    led = Ledger.open(path, init=True)
    for i in range(3):
        assert led.reserve('det', clock(10.0 * i), 3, 600) == (True, i + 1)
    assert led.reserve('det', clock(30.0), 3, 600) == (False, 3)
    # 다시 열어도(감독기·하네스 재시작, "카운터 초기화" 시도) 예산은 그대로다
    again = Ledger.open(path)
    assert again.reserve('det', clock(40.0), 3, 600) == (False, 3)
    # 창이 지나면 다시 쓸 수 있다(0·10초의 기록은 창 밖, 20초의 기록만 남아 이번이 2번째)
    assert again.reserve('det', clock(10.0 + 600.0), 3, 600) == (True, 2)
    # 다른 이름은 따로 센다
    assert again.reserve('other', clock(41.0), 3, 600) == (True, 1)


def test_other_boot_uses_wall_clock(tmp_path):
    led = Ledger.open(str(tmp_path / 'l.json'), init=True)
    led.reserve('det', clock(500.0, wall=1000.0, boot='old'), 3, 600)
    # 재부팅하면 단조 시계가 0부터 다시 시작한다: 이전 부팅의 기록은 벽시계로 잰다
    assert led.used('det', clock(1.0, wall=1100.0, boot='new'), 600) == 1
    assert led.used('det', clock(1.0, wall=1700.0, boot='new'), 600) == 0


def test_tampered_or_broken_ledger_refuses(tmp_path):
    path = str(tmp_path / 'l.json')
    led = Ledger.open(path, init=True)
    led.reserve('det', clock(0.0), 3, 600)
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    data['restarts'] = {}                              # 예산 기록을 손으로 지움
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(data, f)
    with pytest.raises(LedgerError):
        Ledger.open(path)
    with open(path, 'w', encoding='utf-8') as f:
        f.write('{"format": "ts-restart')               # 쓰다 끊긴 파일
    with pytest.raises(LedgerError):
        Ledger.open(path)


def test_atomic_write_leaves_no_tmp(tmp_path):
    path = str(tmp_path / 'l.json')
    led = Ledger.open(path, init=True)
    led.reserve('det', clock(0.0), 3, 600)
    assert not os.path.exists(path + '.tmp')


def test_owner_generation_and_children(tmp_path):
    path = str(tmp_path / 'l.json')
    led = Ledger.open(path, init=True)
    assert led.take_ownership(dict(pid=10, ticks=5, boot='b1')) == 1
    led.set_child('det', dict(pid=11, ticks=6, boot='b1'), 11)
    again = Ledger.open(path)
    assert again.owner()['pid'] == 10 and again.owner()['generation'] == 1
    assert again.children()['det']['pgid'] == 11
    assert again.take_ownership(dict(pid=20, ticks=7, boot='b1')) == 2
    again.drop_child('det')
    again.block('det', '예산 소진')
    third = Ledger.open(path)
    assert third.children() == {} and third.blocked('det') == '예산 소진'
