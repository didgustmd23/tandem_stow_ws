"""현장 배치에서 작업 관리가 쓰는 좌표를 계산한다.

배치 파일(worlds/<world>.layout.yaml)의 등록 지점(정차 자세, 정차 기준선, 통로, 선반)을 읽어
  - 주행·정차 목표(map 좌표)
  - 조작 서버에 보낼 목표(조작 로봇 차체 기준 좌표)
를 낸다. 조작 목표는 모두 "두 로봇이 정차 자세에 정확히 섰다면"의 예상 값이다. 실제 위치의 보정은
정밀 정차(라이다)와 조작 서버(집게 카메라)가 한다. 가제보의 실제 값은 어디에서도 쓰지 않는다.

여기 있는 치수는 로봇·적재함·상자 모델에서 온 값이다(개발 초깃값).
"""
import copy
import math

import yaml

BASE_Z = 0.132                               # 바닥에서 차체 기준점(base_link)까지(m)
TRAY_FLOOR = 0.224 + 0.01 + 0.15 + 0.01      # base_link에서 적재함 바닥 윗면까지(robots/common/tray.urdf.xacro)
BOX = 0.10                                   # 상자 한 변(m)
# 적재함 안의 자리: 적재함 중심에서 앞뒤로 (0.15, 0, -0.15) m, 모두 조작 로봇 쪽으로 0.10 m.
# 조작 로봇에서 먼 쪽 절반은 팔이 닿지 않아 쓰지 않는다.
TRAY_SLOTS_FORWARD = (0.15, 0.0, -0.15)
TRAY_SLOT_LATERAL = 0.10
# 선반 2단 위의 자리: 앞 가장자리에서 0.10 m 안, 좌우로 가운데·왼쪽·오른쪽
SHELF_DEPTH = 0.80
SHELF_INSET = 0.10
SHELF_LATERAL = (0.0, 0.15, -0.15)
SHELF_LEVEL = 1                              # 2단(0부터 센다). 1단은 위에 2단 판이 있어 위에서 내려놓을 수 없다
SHELF_APPROACH = 0.08                        # 선반 위 접근 높이(m)
STANDOFF = 1.2                               # 정차 자세에서 이만큼 뒤가 접근 시작점(Nav2가 데려다주는 곳)
CORRIDOR_WAIT = 1.3                          # 통로 끝에서 이만큼 바깥이 진입 대기 지점·통과 완료 지점


def to_base(point, base):
    """map 좌표의 점 (x, y)를 base = (x, y, yaw)인 차체의 기준 좌표로 옮긴다."""
    dx, dy = point[0] - base[0], point[1] - base[1]
    c, s = math.cos(-base[2]), math.sin(-base[2])
    return c * dx - s * dy, s * dx + c * dy


class Site:
    def __init__(self, layout_path):
        self.layout = yaml.safe_load(open(layout_path))
        self.corridors = self.layout['corridors']
        self.views = {}                          # 팀 -> 지금 자리에 앉은 로봇으로 고쳐 쓴 팀 배치(fleet.py의 재배정)

    def seat(self, team_id, seats, seat_keys, homes):
        """팀의 자리에 앉은 로봇을 바꾼다. seats = {자리: 로봇}, seat_keys = {자리: 배치 파일에서 그 자리의 이름},
        homes = {로봇: 대기 자세}. 정차 자세는 자리를 따라가고(이어받은 로봇이 같은 자리에 선다), 대기 자세는 로봇 것이다."""
        raw = self.layout['teams'][team_id]
        view = copy.deepcopy(raw)
        view['source_park'], view['home'] = {}, {}
        for dest in view['dest'].values():
            dest['park'] = {}
        for seat, rid in seats.items():
            key = seat_keys[seat]
            view[seat] = rid
            view['source_park'][rid] = raw['source_park'][key]
            for rack, dest in raw['dest'].items():
                view['dest'][rack]['park'][rid] = dest['park'][key]
            view['home'][rid] = list(homes[rid])
        self.views[team_id] = view

    def home_of(self, robot_id, home_team):
        """로봇의 대기 자세: 그 로봇의 대기 팀(config/fleet.yaml의 home) 배치에서 읽는다."""
        return tuple(self.layout['teams'][home_team]['home'][robot_id])

    def team_of_station(self, station_id):
        """입고 지점을 맡는 팀의 이름. 없으면 None."""
        for name, team in self.layout['teams'].items():
            if team['dock'] == station_id:
                return name
        return None

    def team(self, team_id):
        return self.views.get(team_id) or self.layout['teams'][team_id]

    # ── 주행·정차 목표(map) ──────────────────────────────────────────────
    def source_dock(self, team_id, robot_id):
        """입고 도크의 (정차 자세, 정차 기준선). 자세는 (x, y, yaw), 기준선은 ((ax, ay), (bx, by))."""
        team = self.team(team_id)
        return tuple(team['source_park'][robot_id]), tuple(map(tuple, team['dock_edge']))

    def dest_dock(self, team_id, robot_id, rack_id):
        dest = self.team(team_id)['dest'][rack_id]
        return tuple(dest['park'][robot_id]), tuple(map(tuple, dest['edge']))

    def home(self, team_id, robot_id):
        return tuple(self.team(team_id)['home'][robot_id])

    @staticmethod
    def standoff(park):
        return park[0] - STANDOFF * math.cos(park[2]), park[1] - STANDOFF * math.sin(park[2]), park[2]

    def corridor_points(self, corridor_id, eastward):
        """통로의 (진입 대기 지점, 통과 완료 지점). 각각 (x, y, yaw)."""
        c = self.corridors[corridor_id]
        west, east = c['x_min'] - CORRIDOR_WAIT, c['x_max'] + CORRIDOR_WAIT
        return ((west, c['y'], 0.0), (east, c['y'], 0.0)) if eastward else ((east, c['y'], math.pi), (west, c['y'], math.pi))

    def corridors_by_preference(self, y):
        """y 좌표에서 가까운 순서의 통로 이름."""
        return sorted(self.corridors, key=lambda cid: abs(self.corridors[cid]['y'] - y))

    def destination_slots(self, team_id):
        """팀이 쓸 수 있는 목적지 자리의 ID 목록(규칙 순서: 선반 순, 자리 순). 예: rack_A-03/L2/0"""
        return [f'{rack}/L{SHELF_LEVEL + 1}/{i}' for rack in self.team(team_id)['slots'] for i in range(len(SHELF_LATERAL))]

    # ── 조작 목표(조작 로봇 차체 기준, 예상 값) ───────────────────────────
    def table_pick(self, team_id):
        """입고 작업대의 집기 예상 지점: 상자를 찾을 때 그 위에서 내려다볼 곳."""
        team = self.team(team_id)
        x, y = to_base((self.layout['pick_x'], team['dock_y']), team['source_park'][team['manipulator']])
        return x, y, self.layout['table_top_z'] - BASE_Z

    def tray(self, manip_park, transport_park):
        """적재함의 예상 자세 (x, y, z, yaw): 바닥 윗면 중심."""
        x, y = to_base(transport_park, manip_park)
        return x, y, TRAY_FLOOR, transport_park[2] - manip_park[2]

    @staticmethod
    def tray_slot(tray, index, lift=0.0):
        """적재함의 index번 자리에 놓인 상자의 중심. lift만큼 위(놓을 때 살짝 띄운다)."""
        x, y, z, yaw = tray
        # 조작 로봇(차체 기준 원점)이 적재함의 어느 쪽에 있는지: 그쪽으로 치우친 자리를 쓴다
        side = 1.0 if -(-x * math.sin(yaw) + y * math.cos(yaw)) > 0 else -1.0
        ox, oy = TRAY_SLOTS_FORWARD[index], side * TRAY_SLOT_LATERAL
        return x + ox * math.cos(yaw) - oy * math.sin(yaw), y + ox * math.sin(yaw) + oy * math.cos(yaw), z + BOX / 2 + lift

    def shelf_place(self, team_id, slot_id, lift=0.01):
        """목적지 자리(예: rack_A-03/L2/1)에 놓을 상자의 중심."""
        rack, level, index = slot_id.split('/')
        manip_park = self.team(team_id)['dest'][rack]['park'][self.team(team_id)['manipulator']]
        world = (self.layout['rack_x'] - SHELF_DEPTH / 2 + SHELF_INSET,
                 self.layout['slots'][rack]['y'] + SHELF_LATERAL[int(index)])
        x, y = to_base(world, manip_park)
        return x, y, self.layout['shelf_top_z'][int(level[1:]) - 1] + BOX / 2 - BASE_Z + lift

    @staticmethod
    def rack_of(slot_id):
        return slot_id.split('/')[0]


def reobserve_park(pose, yaw, detected, expected):
    """재관측 이동(설계 9.7절)의 새 정차 자리. 판정만 한다.
    pose: 조작 로봇의 지금 실제 위치(x, y, 지도), yaw: 정차 자리의 방향(rad),
    detected·expected: 인식한 물체와 예상 지점(조작 로봇 차체 기준, (x, y[, z])).
    결과: (새 정차 자리 (x, y, yaw), 새 자리 기준의 다음 예상 지점 (x, y[, z]), 옮길 거리 m).
    지금 자리에서 (인식 - 예상)만큼 옮기면 물체가 예상 지점에 온다. 방향은 그대로 둔다."""
    dx, dy = detected[0] - expected[0], detected[1] - expected[1]
    c, s = math.cos(yaw), math.sin(yaw)
    new_park = (pose[0] + c * dx - s * dy, pose[1] + s * dx + c * dy, yaw)
    world = (pose[0] + c * detected[0] - s * detected[1], pose[1] + s * detected[0] + c * detected[1])
    bx, by = world[0] - new_park[0], world[1] - new_park[1]
    target = (c * bx + s * by, -s * bx + c * by) + tuple(expected[2:])
    return new_park, target, math.hypot(dx, dy)
