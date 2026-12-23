"""등록 지점의 revision과 지도 버전(설계 7.12절, 시나리오 E-32). 판정만 한다(ROS 없음).

등록 지점은 배치 파일(worlds/<world>.layout.yaml)에 이름이 있는 곳이다.
  STATION  입고 지점(예: IB-01). 정차 자세, 정차 기준선, 작업대의 집기 높이
  RACK     목적지 선반(예: rack_A-03). 선반 위치, 팀별 정차 자세와 정차 기준선
  SLOT     선반 위 자리(예: rack_A-03/L2/0). 상자를 놓을 지도 좌표

지점 ID는 의미가 같으면 지도·배치가 바뀌어도 그대로 둔다. 바뀌는 것은 좌표, 유효성, revision이다.
  - 좌표가 바뀌면(형상 지문이 달라지면) revision을 하나 올린다(MOVED)
  - 쓰지 않게 된 지점은 지우지 않고 inactive_locations에 넣는다(DEACTIVATED). 다시 빼면 ACTIVATED. 둘 다 revision을 올린다
  - 배치에서 ID를 지우면 다시 읽기를 거절한다. 예약·재고·기록이 그 ID를 가리킬 수 있다
선반을 비활성으로 하면 그 선반의 자리도 모두 비활성이다.

지도 버전: 지도 파일(maps/<이름>.yaml) 옆의 정보 파일(maps/<이름>.info.yaml)에 채택한 revision과 그림 파일의 해시를 둔다.
배치 파일의 surveyed_maps는 좌표를 어느 지도의 몇 번째 revision에서 확인했는지 적는다. 둘이 다르면 지도가 바뀐 뒤
지점 좌표를 다시 확인하지 않은 것이다: 작업 관리는 새 작업을 시작하지 않는다.
"""
import copy
import hashlib
import json
import os

import yaml

STATION, RACK, SLOT = 1, 2, 3                 # ts_interfaces/LocationState의 KIND_*와 같다
KIND_NAMES = {STATION: 'STATION', RACK: 'RACK', SLOT: 'SLOT'}
SHELF_LEVEL = 1                               # site.py와 같다(2단, 0부터 센다)
SLOTS_PER_RACK = 3


def slot_ids(rack):
    return [f'{rack}/L{SHELF_LEVEL + 1}/{i}' for i in range(SLOTS_PER_RACK)]


def rack_of(location_id):
    return location_id.split('/')[0]


def _round(value):
    """지문용: 숫자는 1 mm(1e-3)까지만 본다. 부동소수 표기 차이로 revision이 오르지 않게."""
    if isinstance(value, float):
        return round(value, 3)
    if isinstance(value, (list, tuple)):
        return [_round(v) for v in value]
    if isinstance(value, dict):
        return {k: _round(v) for k, v in sorted(value.items())}
    return value


def fingerprint(geometry):
    return hashlib.sha256(json.dumps(_round(geometry), sort_keys=True).encode()).hexdigest()[:16]


def geometry(layout):
    """배치 → {지점 ID: dict(kind, teams, geometry)}. geometry는 그 지점의 좌표에 영향을 주는 값을 모두 담는다."""
    out = {}
    for team_id, team in sorted(layout['teams'].items()):
        sid = team['dock']
        out[sid] = dict(kind=STATION, teams=[team_id], geometry=dict(
            park=team['source_park'], edge=team['dock_edge'], dock_y=team['dock_y'], pick_x=layout['pick_x'],
            table_top_z=layout['table_top_z']))
        for rack in team['slots']:
            entry = out.setdefault(rack, dict(kind=RACK, teams=[], geometry=dict(
                x=layout['rack_x'], y=layout['slots'][rack]['y'], shelf_top_z=layout['shelf_top_z'], dest={})))
            entry['teams'].append(team_id)
            entry['geometry']['dest'][team_id] = team['dest'][rack]
            for i, slot in enumerate(slot_ids(rack)):
                s = out.setdefault(slot, dict(kind=SLOT, teams=[], geometry=dict(
                    x=layout['rack_x'], y=layout['slots'][rack]['y'], index=i, shelf_top_z=layout['shelf_top_z'])))
                s['teams'].append(team_id)
    return out


def inactive_set(layout, locations):
    """비활성 지점: inactive_locations에 적힌 것과 비활성 선반의 자리. 모르는 ID는 따로 돌려준다."""
    listed = set(layout.get('inactive_locations') or [])
    unknown = sorted(listed - set(locations))
    inactive = {loc for loc in locations if loc in listed or rack_of(loc) in listed}
    return inactive, unknown


def layout_problems(old, new):
    """다시 읽기에서 받아들일 수 없는 변경(문제 목록). 비면 받아들일 수 있다.
    - 지점 ID 삭제(지우지 말고 inactive_locations에 넣는다)
    - 팀 구성(팀 이름, 입고 지점, 자리 로봇) 변경: 팀과 로봇은 Fleet 설정이 정한다
    - 통로 변경: 통로 상태·허가가 통로 형상을 전제로 한다. 통로는 작업 관리를 다시 띄워 바꾼다
    - inactive_locations의 모르는 ID"""
    problems = []
    before, after = geometry(old), geometry(new)
    removed = sorted(set(before) - set(after))
    if removed:
        problems.append(f'지점 삭제 {removed}: 지우지 말고 inactive_locations에 넣는다')
    if sorted(old['teams']) != sorted(new['teams']):
        problems.append(f'팀 목록 변경 {sorted(old["teams"])} → {sorted(new["teams"])}')
    for team_id in sorted(set(old['teams']) & set(new['teams'])):
        for key in ('dock', 'manipulator', 'transport'):
            if old['teams'][team_id].get(key) != new['teams'][team_id].get(key):
                problems.append(f'{team_id}.{key} 변경 {old["teams"][team_id].get(key)} → {new["teams"][team_id].get(key)}')
    if _round(old.get('corridors')) != _round(new.get('corridors')):
        problems.append('통로 변경: 작업 관리를 다시 띄워 바꾼다')
    _, unknown = inactive_set(new, after)
    if unknown:
        problems.append(f'inactive_locations에 모르는 지점 {unknown}')
    return problems


class LocationBook:
    """지점 ID → dict(revision, fingerprint, active, kind, teams). 상태 파일에 남아 다시 떠도 revision이 이어진다."""

    def __init__(self, entries=None):
        self.entries = copy.deepcopy(entries or {})

    def apply(self, layout):
        """배치를 반영한다. 바뀐 것의 목록 [dict(location_id, change, revision)]. change는 ADDED, MOVED, DEACTIVATED,
        ACTIVATED, MISSING(배치에 없어진 ID: 비활성으로 두고 항목은 남긴다. 다시 읽기는 이것을 먼저 거절한다)."""
        locations = geometry(layout)
        inactive, _ = inactive_set(layout, locations)
        changes = []
        for loc, g in sorted(locations.items()):
            fp, active = fingerprint(g['geometry']), loc not in inactive
            e = self.entries.get(loc)
            if e is None:
                self.entries[loc] = dict(revision=1, fingerprint=fp, active=active, kind=g['kind'], teams=g['teams'])
                changes.append(dict(location_id=loc, change='ADDED', revision=1, active=active))
                continue
            what = []
            if e['fingerprint'] != fp:
                what.append('MOVED')
            if e['active'] != active:
                what.append('ACTIVATED' if active else 'DEACTIVATED')
            e.update(kind=g['kind'], teams=g['teams'])
            if what:
                e.update(revision=e['revision'] + 1, fingerprint=fp, active=active)
                changes += [dict(location_id=loc, change=w, revision=e['revision'], active=active) for w in what]
        for loc, e in sorted(self.entries.items()):
            if loc not in locations and e['active']:
                e.update(active=False, revision=e['revision'] + 1)
                changes.append(dict(location_id=loc, change='MISSING', revision=e['revision'], active=False))
        return changes

    def revision(self, location_id):
        e = self.entries.get(location_id)
        return e['revision'] if e else 0

    def active(self, location_id):
        e = self.entries.get(location_id)
        return bool(e and e['active'])

    def of_team(self, team_id):
        return {loc: e for loc, e in self.entries.items() if team_id in e['teams']}

    def to_dict(self):
        return copy.deepcopy(self.entries)


def plan_destinations(current, racks, active, taken, fixed_rack=None):
    """실은 물품의 목적지를 지금 유효한 자리로 맞춘다(시나리오 E-32). 판정만 한다.
    current: {작업 ID: 예약한 자리}(한 회차의 물품은 한 선반에 내린다), racks: 팀의 선반 순서,
    active(지점 ID) -> 유효한가, taken: 다른 작업의 예약·재고가 있는 자리(이 작업들의 예약은 빼고 준다),
    fixed_rack: 이미 그 선반 앞에 섰다(내려놓는 중): 그 선반 안에서만 옮긴다.
    결과: {작업 ID: 자리}(바뀌지 않은 것도 담는다), 맞출 수 없으면 None.
    지금 선반을 먼저 본다: 유효한 예약은 그대로 두고, 무효인 것만 같은 선반의 빈 자리로 옮긴다.
    지금 선반에 자리가 모자라면 다른 선반에 모두 옮긴다(한 선반에 다 내릴 수 있어야 한다)."""
    if not current:
        return {}
    now_racks = {rack_of(s) for s in current.values()}
    now_rack = sorted(now_racks)[0] if len(now_racks) == 1 else None
    order = [fixed_rack] if fixed_rack else ([now_rack] if now_rack else []) + [r for r in racks if r != now_rack]
    for rack in order:
        if not active(rack):
            continue
        free = [s for s in slot_ids(rack) if active(s) and s not in taken]
        keep = {task: slot for task, slot in current.items() if slot in free and rack_of(slot) == rack}
        spare = [s for s in free if s not in keep.values()]
        need = [task for task in current if task not in keep]      # 실은 순서대로(적재함 자리 순)
        if len(need) <= len(spare):
            return {**keep, **dict(zip(need, spare))}
    return None


def image_sha256(map_yaml):
    with open(map_yaml, encoding='utf-8') as f:
        image = yaml.safe_load(f)['image']
    path = image if os.path.isabs(image) else os.path.join(os.path.dirname(map_yaml), image)
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def info_path(map_yaml):
    return os.path.splitext(map_yaml)[0] + '.info.yaml'


def map_id(map_yaml):
    return os.path.splitext(os.path.basename(map_yaml))[0]


def map_status(map_yaml, layout):
    """지금 쓰는 지도와 배치 좌표가 맞는가: dict(ok, map_id, map_revision, detail).
    map_yaml이 비면 확인하지 않는다(ok, revision 0): 지도를 모르는 실행(시험 하네스)."""
    if not map_yaml:
        return dict(ok=True, map_id='', map_revision=0, detail='지도를 지정하지 않아 지도 버전을 확인하지 않는다')
    mid = map_id(map_yaml)
    try:
        with open(info_path(map_yaml), encoding='utf-8') as f:
            info = yaml.safe_load(f) or {}
        revision = int(info['map_revision'])
    except (OSError, KeyError, TypeError, ValueError) as e:
        return dict(ok=False, map_id=mid, map_revision=0, detail=f'지도 정보 파일을 읽지 못했다({e}): scripts/map_info.py로 채택한다')
    try:
        actual = image_sha256(map_yaml)
    except (OSError, KeyError, TypeError) as e:
        return dict(ok=False, map_id=mid, map_revision=revision, detail=f'지도 그림을 읽지 못했다({e})')
    if actual != info.get('image_sha256'):
        return dict(ok=False, map_id=mid, map_revision=revision,
                    detail=f'지도 그림이 채택한 revision {revision}과 다르다: scripts/map_info.py로 다시 채택하고 지점 좌표를 확인한다')
    surveyed = (layout.get('surveyed_maps') or {}).get(mid)
    if surveyed != revision:
        return dict(ok=False, map_id=mid, map_revision=revision,
                    detail=f'배치 좌표는 {mid} revision {surveyed}에서 확인했다(지금 지도 {revision}): 지점 좌표를 다시 확인한 뒤 '
                           f'surveyed_maps를 고친다')
    return dict(ok=True, map_id=mid, map_revision=revision, detail=f'{mid} revision {revision}')
