"""LLM이 낸 글에서 계획을 꺼내 형식을 검사한다(Agent 어댑터 쪽의 검사).

여기서 걸리는 것은 "형식 오류"다: 출력을 버리고 FALLBACK으로 처리하며 작업 관리에 보내지 않는다(설계 5.2절).
내용이 옳은지(대상·권한·근거·전제)는 작업 관리의 검증기가 본다. 이 검사를 통과했다고 계획이 받아들여지는 것이 아니다.

LLM은 발신 필드(sender_agent_id, agent_session_id, agent_receive_generation)와 plan_id, snapshot_id를 정하지 못한다.
출력에 그런 필드가 들어 있어도 버린다. 그 값은 어댑터(central_agent.py)가 채운다.
"""
import json
import re

OPERATIONS = ('NAVIGATE_TO', 'REQUEST_CORRIDOR', 'WAIT', 'LOCK_HANDOFF', 'UNLOCK_HANDOFF',
              'PICK_AND_STOW', 'UNLOAD_AND_PLACE', 'CONFIRM_LOAD', 'RETRACT_ARM')
ROLES = ('MANIPULATOR', 'TRANSPORTER')
FAIL_TERMINATE = 'FAIL_TERMINATE'
ADAPTER_FIELDS = ('sender_agent_id', 'agent_session_id', 'agent_receive_generation', 'plan_id', 'plan_revision',
                  'snapshot_id', 'schema_version', 'map_revision', 'location_revision')
# 좌표·자세 칸. LLM은 등록 지점 ID만 고른다(설계 7.12절). 이런 칸이 있으면 답 전체를 버린다
COORDINATE_KEYS = ('x', 'y', 'z', 'yaw', 'theta', 'pose', 'position', 'orientation', 'coordinates', 'goal_pose')
MAX_STEPS = 64
MAX_TEXT = 200_000


class FormatError(Exception):
    """LLM 출력의 형식이 계획으로 쓸 수 없다."""


def extract_json(text):
    """글에서 JSON 객체 하나를 꺼낸다. 코드 울타리(```json ... ```)나 앞뒤의 설명 글은 걷어낸다."""
    if not isinstance(text, str) or not text.strip():
        raise FormatError('EMPTY_OUTPUT')
    if len(text) > MAX_TEXT:
        raise FormatError('OUTPUT_TOO_LONG')
    fenced = re.search(r'```(?:json)?\s*(\{.*\})\s*```', text, re.S)
    body = fenced.group(1) if fenced else text[text.find('{'):text.rfind('}') + 1]
    if not body:
        raise FormatError('NO_JSON_OBJECT')
    try:
        value = json.loads(body)
    except json.JSONDecodeError as e:
        raise FormatError(f'JSON_PARSE:{e.msg}')
    if not isinstance(value, dict):
        raise FormatError('NOT_AN_OBJECT')
    return value


def text_field(obj, name, where, required=False):
    value = obj.get(name, '')
    if value is None:
        value = ''
    if not isinstance(value, str):
        raise FormatError(f'NOT_TEXT:{where}.{name}')
    if required and not value:
        raise FormatError(f'MISSING:{where}.{name}')
    return value


def text_list(obj, name, where):
    value = obj.get(name) or []
    if not isinstance(value, list) or not all(isinstance(x, str) for x in value):
        raise FormatError(f'NOT_TEXT_LIST:{where}.{name}')
    return list(value)


def reject_coordinates(obj, where):
    found = [k for k in COORDINATE_KEYS if k in obj]
    if found:
        raise FormatError(f'COORDINATES_NOT_ALLOWED:{where}:{",".join(found)}')


def stamp_revisions(plan, snapshot):
    """계획에 지금 지도 revision과 단계마다 지점 revision을 적는다(어댑터가 채우는 값이다. LLM은 정하지 않는다).
    작업 관리의 검증기가 이 값으로 바뀐 지점·지도의 낡은 계획을 거절한다."""
    known = {loc['location_id']: loc for loc in snapshot.get('locations') or []}
    plan['map_revision'] = int(snapshot.get('map_revision', 0))
    for step in plan['steps']:
        loc = known.get(step.get('location_id') or '')
        step['location_revision'] = int(loc['revision']) if loc else 0
    return plan


def parse_plan(text):
    """LLM 출력 → 계획 사전(AgentPlan의 내용 필드만). 형식이 틀리면 FormatError.
    돌려주는 값: (계획, 버린 필드 이름 목록). 버린 필드는 LLM이 정할 수 없는데 써 넣은 것들이다.
    LLM이 "계획할 것이 없다"({"no_action": true})고 답했으면 계획 자리에 None을 돌려준다."""
    raw = extract_json(text)
    dropped = [f for f in ADAPTER_FIELDS if f in raw]
    if raw.get('no_action') is True:
        return None, dropped
    reject_coordinates(raw, 'plan')
    plan = dict(team_id=text_field(raw, 'team_id', 'plan', required=True),
                task_ids=text_list(raw, 'task_ids', 'plan'),
                explanation=text_field(raw, 'explanation', 'plan')[:1000], steps=[])
    if not plan['task_ids']:
        raise FormatError('MISSING:plan.task_ids')
    steps = raw.get('steps')
    if not isinstance(steps, list) or not steps:
        raise FormatError('MISSING:plan.steps')
    if len(steps) > MAX_STEPS:
        raise FormatError(f'TOO_MANY_STEPS:{len(steps)}')
    for i, s in enumerate(steps):
        where = f'steps[{i}]'
        if not isinstance(s, dict):
            raise FormatError(f'NOT_AN_OBJECT:{where}')
        reject_coordinates(s, where)
        step = dict(step_key=text_field(s, 'step_key', where, required=True),
                    operation=text_field(s, 'operation', where, required=True),
                    robot_role=text_field(s, 'robot_role', where, required=True),
                    task_id=text_field(s, 'task_id', where), robot_id=text_field(s, 'robot_id', where),
                    object_id=text_field(s, 'object_id', where), location_id=text_field(s, 'location_id', where),
                    depends_on=text_list(s, 'depends_on', where),
                    on_failure=text_field(s, 'on_failure', where) or FAIL_TERMINATE,
                    terminal=s.get('terminal', False), preconditions=[])
        if step['operation'] not in OPERATIONS:
            # 허용 목록에 없는 동작(바퀴 속도, 관절 명령, 안전 해제 등)은 계획에 쓸 수 없다
            raise FormatError(f'OPERATION_NOT_ALLOWED:{where}:{step["operation"]}')
        if step['robot_role'] not in ROLES:
            raise FormatError(f'UNKNOWN_ROLE:{where}:{step["robot_role"]}')
        if not isinstance(step['terminal'], bool):
            raise FormatError(f'NOT_BOOLEAN:{where}.terminal')
        conditions = s.get('preconditions') or []
        if not isinstance(conditions, list):
            raise FormatError(f'NOT_A_LIST:{where}.preconditions')
        for j, c in enumerate(conditions):
            if not isinstance(c, dict):
                raise FormatError(f'NOT_AN_OBJECT:{where}.preconditions[{j}]')
            step['preconditions'].append({k: text_field(c, k, f'{where}.preconditions[{j}]', required=(k != 'robot_id'))
                                          for k in ('precondition_id', 'condition_owner', 'robot_id', 'predicate')})
        plan['steps'].append(step)
    return plan, dropped
