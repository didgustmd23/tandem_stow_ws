"""사후 조치: 사람이 확인한 뒤 격리·폐쇄·정지를 하나씩 푸는 판정(설계 9.5·9.6·9.10절). 판정만 한다(ROS 없음).

원칙(설계 9.5절 "사람은 사후에 원인 수정·물체 정리·재등록을 할 수 있다 … 사후 조치도 실제 상태 대조를
생략하거나 모든 잠금을 한 번에 지우지 않는다", 14절 "리셋 범위 확정 전에는 D가 ClearFault를 자동 호출하지 않는다"):
  - 운영자 요청(대상·사유)이 있어야만 푼다. 시간 경과·알림 응답·LLM 요청만으로는 풀지 않는다
  - 작업 관리가 실제 상태(구동 게이트의 정지, 실행기 응답, 위치 추정, 적재·보유 센서, 작업대 점유)를 대조한 뒤에만 푼다
  - 대상 하나씩 푼다. 조건이 맞지 않는 것은 남기고 그 이유를 돌려준다
  - 다 쓴 복구 예산은 다시 주지 않는다(재발급 기준은 설계에서도 미정). 같은 물체를 다시 받으면 새 회차다

각 함수는 막는 이유의 목록을 돌려준다(비면 풀어도 된다).
"""

FAILURE_EVENT, CORRIDOR, SAFE_STOP, ROBOT_FAULT = 1, 2, 3, 4   # ts_interfaces/PostActionRelease의 KIND_*와 같다
KIND_NAMES = {FAILURE_EVENT: '실패 사건', CORRIDOR: '통로', SAFE_STOP: '전체 정지', ROBOT_FAULT: '고장 로봇'}

# 실패 사건으로 걸린 구동 잠금 가운데 사후 조치가 풀 수 있는 것: 적재 이탈 보호(실행기), 재시작 뒤 세움(작업 관리),
# 인계(실행기). 전체 정지(safe_stop)와 고장(fault)은 각자의 해제 경로로만 푼다
EVENT_LOCKS = ('protection:load', 'restart', 'handover')


def robot_blockers(f):
    """로봇 하나를 다시 쓰게 해도 되는가. f:
    robot, role(manipulator·transport), stopped(True/False/None), executor(bool), pose(None이면 모름),
    in_corridor(통로 ID 또는 ''), cargo(운송: 비어 있지 않은 자리 목록, None이면 적재 판정 없음),
    in_hand(조작: True/False, None이면 보유 판정 없음)."""
    r, out = f['robot'], []
    if f.get('stopped') is not True:
        out.append(f'{r}의 실제 정지를 확인하지 못했다' if f.get('stopped') is None else f'{r}가 움직이고 있다')
    if not f.get('executor'):
        out.append(f'{r}의 실행기가 응답하지 않는다')
    if f.get('pose') is None:
        out.append(f'{r}의 위치를 모른다')
    if f.get('in_corridor'):
        out.append(f'{r}가 통로 {f["in_corridor"]} 안에 있다')
    if f.get('role') == 'transport':
        if f.get('cargo') is None:
            out.append(f'{r}의 적재 판정이 없다')
        elif f['cargo']:
            out.append(f'{r}의 적재함에 물품이 있다({", ".join(f["cargo"])}): 치운 뒤 다시 요청한다')
    if f.get('role') == 'manipulator':
        if f.get('in_hand') is None:
            out.append(f'{r}의 집게 보유 판정이 없다')
        elif f['in_hand']:
            out.append(f'{r}의 집게에 물체가 있다')
    return out


def fault_blockers(f):
    """고장 로봇을 예비로 되돌려도 되는가: 로봇 조건 + 건전성(실행기·Nav2·구동 게이트) 정상."""
    out = robot_blockers(f)
    if not f.get('healthy'):
        out.append(f'{f["robot"]}의 건전성이 정상이 아니다(실행기·Nav2·구동 게이트)')
    return out


def object_blockers(obj, carried_by):
    """물체의 격리를 풀어도 되는가. carried_by: 그 물체를 싣고 있다고 기록된 팀(없으면 '')."""
    return [f'{obj}가 {carried_by}의 적재 기록에 남아 있다'] if carried_by else []


def station_blockers(station, occupied):
    """입고 지점의 격리를 풀어도 되는가. occupied: 작업대 점유 센서(True/False, None이면 값이 없거나 오래됐다)."""
    if occupied is None:
        return [f'{station} 작업대 점유 센서 값이 없다']
    return [f'{station} 작업대에 물체가 남아 있다: 치운 뒤 다시 요청한다'] if occupied else []


def corridor_blockers(cid, robots):
    """막힌 통로를 비워도 되는가(설계 9.6절 "통로는 완전 이탈 관측 후 해제"). robots: {로봇: 'outside'|'inside'|None(위치 모름)}.
    장애물이 치워졌는지는 관측할 수단이 없어 판정하지 않는다(운영자 사유로 기록만 한다)."""
    out = []
    for robot, where in sorted(robots.items()):
        if where is None:
            out.append(f'{robot}의 위치를 몰라 {cid} 밖에 있는지 확인할 수 없다')
        elif where == 'inside':
            out.append(f'{robot}가 {cid} 안에 있다')
    return out


def safe_stop_blockers(stopped):
    """전체 정지를 풀어도 되는가(설계 9.5절 "필요한 로봇의 실제 정지·가용성·원장 대조"). stopped: {로봇: True/False/None}."""
    return [f'{r}의 실제 정지를 확인하지 못했다' if s is None else f'{r}가 움직이고 있다'
            for r, s in sorted(stopped.items()) if s is not True]
