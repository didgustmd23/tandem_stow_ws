"""Fleet 모델과 역할별 예비 재배정(설계 9.10절, 13.2절, 시험 E-33). 판정만 한다(ROS 없음).

로봇마다 역할·능력(공구, 적재함 자리 수)·상태·배정 세대를 둔다. 팀은 자리 두 개(조작, 운송)이고 자리에 앉은 로봇은
바뀔 수 있다. 배치 파일의 정차 자세는 자리에 딸린다(자리를 이어받은 로봇이 같은 자리에 선다). 대기·충전 자리는 로봇에
딸린다(config/fleet.yaml의 home).

상태
  AVAILABLE  예비. 어느 팀에도 앉지 않았다
  ASSIGNED   팀의 자리에 앉았다
  FAULT      고장으로 자리에서 내렸다. 자동으로 돌아오지 않는다. 사람의 사후 조치(post_action.py, reinstate)로만
             예비(AVAILABLE)가 된다

재배정(substitute)은 작업 관리가 아래 조건을 모두 확인한 뒤에만 한다(substitution_blockers가 하나라도 내면 하지 않는다).
  - 고장 로봇의 실제 정지(구동 게이트의 정지 판정)와 구동 잠금
  - 팀에 실은 물품이 없다, 인계 잠금 중이 아니다, 조작이 진행 중이 아니다(회수·인계 절차가 없다)
  - 고장 로봇이 통로 안이거나 통로를 쥐고 있지 않다, 그 자리의 정차 자세를 막고 있지 않다, 위치를 안다
그리고 같은 역할·능력의 예비가 실제로 쓸 수 있을 때(위치 추정, 정지, 실행기·주행 서버 응답, 저전력 아님).
재배정하면 팀의 배정 세대가 하나 오른다. 앞 세대의 명령은 배정 확인에서 거절된다(task_manager의 on_assignment_check).
"""
import copy
import math

AVAILABLE, ASSIGNED, FAULT = 'AVAILABLE', 'ASSIGNED', 'FAULT'
SEATS = ('manipulator', 'transport')
ROLE_OF_SEAT = {'manipulator': 'MANIPULATOR', 'transport': 'TRANSPORTER'}
# 고장 로봇의 중심이 정차 자세와 그 접근 시작점(Site.standoff)을 잇는 선분에서 이보다 가까우면 그 자리를 막고 있다고 본다(m).
# 고장 로봇 외곽의 반 대각선(약 0.71)과 들어올 로봇의 반 폭(0.45)에 여유 0.05를 더한 값. 정차 자세 한 점만 1.0 m로 보던
# 때는 진입로 가운데(정차 자세에서 1.4 m)에 선 고장 로봇을 놓쳐 예비가 정차하지 못했다(docs/fleet.md 6절)
PARK_CLEARANCE = 1.2


class FleetError(ValueError):
    pass


class Fleet:
    def __init__(self, config, layout_teams, active, team_ids):
        self.robots = {}
        for rid in active:
            c = (config.get('robots') or {}).get(rid)
            if c is None:
                raise FleetError(f'{rid}가 Fleet 목록(config/fleet.yaml)에 없다')
            if c.get('role') not in ROLE_OF_SEAT.values():
                raise FleetError(f'{rid}의 역할 {c.get("role")!r}을 모른다')
            self.robots[rid] = dict(role=c['role'], tool=c.get('tool', ''), payload=int(c.get('payload', 0)),
                                    home_team=c.get('home', ''), state=AVAILABLE, team='', seat='', generation=0,
                                    fault='')
        self.seats, self.seat_key, self.generation = {}, {}, {}
        for team in team_ids:
            lt = layout_teams[team]
            self.seats[team], self.seat_key[team], self.generation[team] = {}, {}, 1
            for seat in SEATS:
                rid = lt[seat]
                if rid not in self.robots:
                    raise FleetError(f'팀 {team}의 {seat} 자리 로봇 {rid}가 이번 Fleet에 없다')
                if self.robots[rid]['role'] != ROLE_OF_SEAT[seat]:
                    raise FleetError(f'{rid}의 역할 {self.robots[rid]["role"]}은 {team}의 {seat} 자리에 맞지 않는다')
                self.seat_key[team][seat] = rid           # 배치 파일에서 이 자리의 정차 자세를 찾는 이름
                self._sit(team, seat, rid, 1)

    def _sit(self, team, seat, rid, generation):
        self.seats[team][seat] = rid
        self.robots[rid].update(state=ASSIGNED, team=team, seat=seat, generation=generation)

    def team_of(self, rid):
        r = self.robots.get(rid)
        return r['team'] if r and r['state'] == ASSIGNED else None

    def compatible(self, seat, rid, spare):
        """spare가 rid의 자리를 대신할 수 있는가: 같은 역할, 같은 공구(조작) 또는 같거나 큰 적재함(운송)."""
        a, b = self.robots[rid], self.robots[spare]
        if b['role'] != ROLE_OF_SEAT[seat] or b['role'] != a['role']:
            return False
        if b['role'] == 'MANIPULATOR':
            return b['tool'] == a['tool']
        return b['payload'] >= a['payload']

    def spares(self, team, seat):
        """그 자리를 대신할 수 있는 예비(AVAILABLE) 목록. 실제로 쓸 수 있는지는 작업 관리가 따로 확인한다."""
        rid = self.seats[team][seat]
        return [s for s, r in sorted(self.robots.items()) if r['state'] == AVAILABLE and self.compatible(seat, rid, s)]

    def substitute(self, team, seat, spare, reason):
        """자리의 로봇을 예비로 바꾼다. 앞 로봇은 FAULT. 결과: 새 배정 세대."""
        old = self.seats[team][seat]
        if not self.compatible(seat, old, spare) or self.robots[spare]['state'] != AVAILABLE:
            raise FleetError(f'{spare}는 {team}의 {seat} 자리({old})를 대신할 수 없다')
        self.robots[old].update(state=FAULT, team='', seat='', fault=reason)
        self.generation[team] += 1
        self._sit(team, seat, spare, self.generation[team])
        return self.generation[team]

    def mark_fault(self, rid, reason):
        """예비(AVAILABLE)가 고장났다: 예비 목록에서 뺀다. 자리에 앉은 로봇은 substitute로만 내린다."""
        r = self.robots[rid]
        if r['state'] == AVAILABLE:
            r.update(state=FAULT, fault=reason)

    def reinstate(self, rid):
        """고장 로봇을 예비(AVAILABLE)로 되돌린다. 사후 조치에서 작업 관리가 실제 상태를 확인한 뒤에만 부른다
        (post_action.fault_blockers). 자리로 바로 돌아가지 않는다: 예비로서 다음 재배정을 기다린다.
        배정 세대는 그대로 둔다(옛 세대의 명령은 계속 거절된다)."""
        r = self.robots.get(rid)
        if r is None or r['state'] != FAULT:
            raise FleetError(f'{rid}는 고장 상태가 아니다({r["state"] if r else "없는 로봇"})')
        r.update(state=AVAILABLE, team='', seat='', fault='')

    def to_dict(self):
        return dict(robots=copy.deepcopy(self.robots), seats=copy.deepcopy(self.seats),
                    seat_key=copy.deepcopy(self.seat_key), generation=dict(self.generation))

    def restore(self, data):
        """상태 파일의 배정·고장을 되살린다(지금 Fleet에 있는 로봇·팀만). 고장은 그대로 남는다."""
        for rid, r in data.get('robots', {}).items():
            if rid in self.robots:
                self.robots[rid].update({k: r[k] for k in ('state', 'team', 'seat', 'generation', 'fault') if k in r})
        for team, seats in data.get('seats', {}).items():
            if team in self.seats:
                self.seats[team].update(seats)
                self.seat_key[team].update(data.get('seat_key', {}).get(team, {}))
                self.generation[team] = int(data.get('generation', {}).get(team, self.generation[team]))


def park_distance(pose, park):
    """점에서 정차 자세(점) 또는 정차 자세~접근 시작점 선분까지의 거리."""
    if len(park) < 4:
        return math.hypot(park[0] - pose[0], park[1] - pose[1])
    ax, ay, bx, by = park[:4]
    dx, dy = bx - ax, by - ay
    n = dx * dx + dy * dy
    t = 0.0 if n == 0 else max(0.0, min(1.0, ((pose[0] - ax) * dx + (pose[1] - ay) * dy) / n))
    return math.hypot(ax + t * dx - pose[0], ay + t * dy - pose[1])


def substitution_blockers(f):
    """고장 로봇을 바꿔도 되는가(설계 9.10절). f는 작업 관리가 모은 사실(dict). 막는 사유 목록(비면 바꿔도 된다).
    키: stopped(실제 정지 True/False/None), locked(잠금 수락), carrying(팀에 실은 물품 수), in_handover, arm_busy,
        in_corridor(통로 이름 또는 ''), corridor_owner(쥔 통로 목록), pose(x, y 또는 None),
        parks(그 자리가 쓰는 정차 자세: (x, y) 또는 접근 시작점까지의 선분 (x, y, 접근 x, 접근 y))."""
    why = []
    if f.get('stopped') is not True:
        why.append('고장 로봇의 실제 정지를 확인하지 못했다')
    if not f.get('locked'):
        why.append('고장 로봇의 구동 잠금이 받아들여지지 않았다')
    if f.get('carrying'):
        why.append(f'팀에 실은 물품이 {f["carrying"]}개 있다(회수·인계 절차가 없다)')
    if f.get('in_handover'):
        why.append('인계 잠금 중이다')
    if f.get('arm_busy'):
        why.append('조작이 진행 중이다')
    if f.get('in_corridor'):
        why.append(f'고장 로봇이 통로 {f["in_corridor"]} 안에 있다')
    if f.get('corridor_owner'):
        why.append(f'고장 로봇이 통로 {", ".join(f["corridor_owner"])}를 쥐고 있다')
    pose = f.get('pose')
    if pose is None:
        why.append('고장 로봇의 위치를 모른다')
    else:
        near = [p for p in f.get('parks', []) if park_distance(pose, p) < PARK_CLEARANCE]
        if near:
            why.append(f'고장 로봇이 정차 자세 {tuple(near[0][:2])}나 그 진입로를 막고 있다')
    return why


def spare_blockers(f):
    """예비를 지금 쓸 수 있는가. 키: localized, stopped, executor, navigation, battery_low, halted.
    조작 자리(manipulator=True)면 manipulation(조작 서버 응답), arm_stowed, in_hand(False여야 빈 집게)도 본다. 막는 사유 목록."""
    why = []
    if not f.get('localized'):
        why.append('위치 추정이 없다')
    if f.get('stopped') is not True:
        why.append('정지 상태를 확인하지 못했다(구동 게이트)')
    if not f.get('executor'):
        why.append('실행기가 응답하지 않는다')
    if not f.get('navigation'):
        why.append('주행 서버가 응답하지 않는다')
    if f.get('battery_low'):
        why.append('저전력')
    if f.get('halted'):
        why.append(f'보류로 막혀 있다({f["halted"]})')
    if f.get('manipulator'):
        # 조작 자리: 조작 서버가 응답하고(실행기가 본다), 팔이 접혀 있고, 집게가 비어 있어야 한다(보유 감시가 "없다"를 낸다)
        if not f.get('manipulation'):
            why.append('조작 서버가 응답하지 않는다')
        if not f.get('arm_stowed'):
            why.append('팔이 접혀 있지 않다')
        if f.get('in_hand') is not False:
            why.append('집게가 비었는지 확인하지 못했다' if f.get('in_hand') is None else '집게에 물체가 있다')
    return why
