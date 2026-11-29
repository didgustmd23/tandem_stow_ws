"""작업 관리 입력의 상식 검사(보안 검토 0단계 4번, docs/auth-design.md 9.4절).

발신자 인증이 아니다. DDS 보안이 없으면 노드 이름은 속일 수 있고, 메시지마다 누가 보냈는지도 알 수 없다.
같은 도메인의 아무 프로세스가 입고·적재·위치·잔량을 거짓으로 낼 때 그것을 그대로 믿고 움직이는 일을 줄인다.

  발행자 목록  입력 토픽마다 발행해도 되는 노드를 정해 두고(config/input_sources.yaml), 그 밖의 발행자가 보이거나
               같은 이름이 둘이면 그 입력을 믿지 않는다. 메시지 하나하나가 아니라 토픽의 발행자 목록을 본다
  내용         입고: 비어 있는 ID, 이미 진행 중이거나 놓인 물품
               위치: 로봇이 낼 수 없는 속도의 순간 이동
               적재: 실행기가 등록한 물품이 작업 관리가 실었다고 기록한 것과 다름

여기에는 ROS가 없다(판정만 한다). 무엇을 멈출지는 작업 관리가 정한다.
"""
import math

import yaml

KEYS = ('receipts', 'load_state', 'amcl_pose', 'battery_state', 'battery_low', 'actuation_state')
POSE_MAX_SPEED = 1.5        # m/s. A200의 최고 속도(1.0 m/s)에 여유를 둔다
POSE_MARGIN = 1.0           # m. 위치 추정이 수렴하면서 한 번에 옮겨 가는 거리의 여유


def load_sources(path, extra=()):
    """발행해도 되는 노드: {키: [노드 전체 이름 틀]}. 틀의 {robot}은 로봇 이름으로 바뀐다.
    extra는 '키=노드' 문자열들(시험 도구가 자기 이름을 더할 때)."""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    sources = {}
    for key in KEYS:
        value = data.get(key)
        if not isinstance(value, list) or not all(isinstance(v, str) and v.startswith('/') for v in value):
            raise ValueError(f'{path}: {key}는 "/"로 시작하는 노드 이름의 목록이어야 한다')
        sources[key] = list(value)
    for item in extra:
        key, sep, node = item.partition('=')
        if not sep or key not in KEYS or not node.startswith('/'):
            raise ValueError(f'추가 발행자 {item!r}: "키=/노드" 형식이어야 하고 키는 {KEYS} 중 하나')
        sources[key].append(node)
    return sources


def full_name(namespace, name):
    namespace = namespace or '/'
    return (namespace.rstrip('/') + '/' + name) if namespace != '/' else '/' + name


UNKNOWN_NAME = '_NODE_NAME_UNKNOWN_'     # 디스커버리가 발행자의 노드 정보를 아직 받지 못했을 때의 이름(시작 직후에 잠깐 보인다)
UNKNOWN_HOLD = 5.0                       # 이름을 모르는 발행자가 이만큼(초) 계속 남아 있으면 정해 두지 않은 발행자로 본다


def unknown_publishers(endpoints):
    """이름을 아직 모르는 발행자의 수."""
    return sum(1 for _, n in endpoints if n == UNKNOWN_NAME)


def unexpected_publishers(sources, key, robot, endpoints):
    """endpoints: [(namespace, name)]. 발행해도 되는 노드가 아닌 것과, 같은 이름이 둘 이상인 것의 설명 목록.
    이름을 아직 모르는 발행자는 여기서 세지 않는다(unknown_publishers로 따로 보고 오래 남을 때만 문제로 본다)."""
    allowed = {pattern.format(robot=robot) for pattern in sources[key]}
    names = [full_name(ns, n) for ns, n in endpoints if n != UNKNOWN_NAME]
    problems = sorted({n for n in names if n not in allowed})
    problems += sorted({f'{n}(같은 이름 {names.count(n)}개)' for n in names if n in allowed and names.count(n) > 1})
    return problems


def receipt_problem(receipt_id, object_id, live_objects):
    """입고 사건 내용의 문제. 없으면 ''. live_objects: 진행 중인 작업의 물품과 선반에 놓인 물품."""
    if not receipt_id.strip():
        return '입고 사건 ID가 비어 있다'
    if not object_id.strip():
        return '물품 ID가 비어 있다'
    if object_id in live_objects:
        return f'물품 {object_id}는 이미 진행 중이거나 선반에 놓여 있다'
    return ''


def pose_jump(previous, current, max_speed=POSE_MAX_SPEED, margin=POSE_MARGIN):
    """previous, current: (x, y, 단조 시각). 로봇이 낼 수 없는 속도로 옮겨 갔으면 설명, 아니면 ''.
    시각은 받은 때의 벽시계다. 시뮬레이션이 실시간보다 느리면 허용 거리가 넉넉해진다(놓치는 쪽이 아니라 봐주는 쪽)."""
    if previous is None:
        return ''
    distance = math.hypot(current[0] - previous[0], current[1] - previous[1])
    allowed = max_speed * max(0.0, current[2] - previous[2]) + margin
    if not math.isfinite(distance) or distance > allowed:
        return f'위치가 {distance:.2f} m 옮겨 갔다(허용 {allowed:.2f} m)'
    return ''


def load_mismatch(robot_id, expected_robot, slot_ids, slot_states, carrying):
    """적재 판정이 작업 관리의 기록과 어긋나면 설명, 아니면 ''.
    slot_ids: 실행기가 확인 절차로 등록한 자리별 물품 ID. carrying: {자리 번호: 물품 ID}(작업 관리가 실었다고 확인한 것)."""
    if robot_id != expected_robot:
        return f'적재 판정의 로봇 ID가 {robot_id!r}다({expected_robot}이어야 한다)'
    if len(slot_ids) != len(slot_states):
        return '적재 판정의 자리 수가 맞지 않는다'
    reported = {i: oid for i, oid in enumerate(slot_ids) if oid}
    if reported != carrying:
        show = lambda d: ', '.join(f'자리 {i}: {o}' for i, o in sorted(d.items())) or '없음'   # noqa: E731
        return f'실행기의 적재({show(reported)})가 작업 관리가 실은 것({show(carrying)})과 다르다'
    return ''
