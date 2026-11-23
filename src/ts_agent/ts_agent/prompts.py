"""중앙 Agent가 LLM에 보내는 글(지시문과 상태)을 만든다.

지시문은 역할, 쓸 수 있는 동작, 금지 행동(설계 5.2절), 출력 형식을 정한다. 상태는 FleetSnapshot을 JSON으로 넣는다.
어떤 추론 백엔드를 쓰든 이 글은 같다(backend.py). 모의 LLM도 이 글에서 상태를 읽는다.
"""
import json

from ts_agent.plan_format import OPERATIONS

SNAPSHOT_OPEN, SNAPSHOT_CLOSE = '<snapshot>', '</snapshot>'

def example_plan():
    """지시문에 넣는 예시 계획. 실제 상태에는 없는 ID를 써서, 베낀 답은 작업 관리의 검증에서 걸리게 한다."""
    m, t, station, rack = 'robot_91', 'robot_92', 'IB-99', 'rack_Z-01'
    steps = []

    def add(key, op, robot, depends, location='', task=False, terminal=False):
        steps.append(dict(step_key=key, operation=op, robot_role='MANIPULATOR' if robot == m else 'TRANSPORTER',
                          robot_id=robot, task_id='task-9001' if task else '', object_id='box_9001' if task else '',
                          location_id=location, depends_on=depends, on_failure='FAIL_TERMINATE', terminal=terminal))

    add('to_source_m', 'NAVIGATE_TO', m, [], station)
    add('to_source_t', 'NAVIGATE_TO', t, [], station)
    add('lock_source', 'LOCK_HANDOFF', m, ['to_source_m', 'to_source_t'])
    add('load_task-9001', 'PICK_AND_STOW', m, ['lock_source'], station, task=True)
    add('confirm_task-9001', 'CONFIRM_LOAD', t, ['load_task-9001'], task=True)
    add('unlock_source', 'UNLOCK_HANDOFF', m, ['confirm_task-9001'])
    add('corridor_m', 'REQUEST_CORRIDOR', m, ['unlock_source'])
    add('corridor_t', 'REQUEST_CORRIDOR', t, ['unlock_source'])
    add('to_rack_m', 'NAVIGATE_TO', m, ['corridor_m'], rack)
    add('to_rack_t', 'NAVIGATE_TO', t, ['corridor_t'], rack)
    add('lock_rack', 'LOCK_HANDOFF', m, ['to_rack_m', 'to_rack_t'])
    add('unload_task-9001', 'UNLOAD_AND_PLACE', m, ['lock_rack'], f'{rack}/L1/0', task=True)
    add('unlock_rack', 'UNLOCK_HANDOFF', m, ['unload_task-9001'], terminal=True)
    return dict(team_id='team_9', task_ids=['task-9001'], steps=steps,
                explanation='대기 작업 1개를 빈 자리가 있는 rack_Z-01에 넣는다', no_action=False)


EXAMPLE = json.dumps(example_plan(), ensure_ascii=False)

SYSTEM = f"""너는 창고의 중앙 계획 Agent다. 조작 로봇(MANIPULATOR)과 운송 로봇(TRANSPORTER)이 한 팀으로 입고 지점의 물품을
선반 자리로 옮긴다. 주어진 상태(snapshot)만 근거로, 한 팀의 다음 한 회차(입고 지점에서 싣고 → 통로를 건너 → 선반에
내려놓기)의 전체 계획을 JSON 객체 하나로 낸다.

쓸 수 있는 동작(operation)은 다음뿐이다: {', '.join(OPERATIONS)}.
  NAVIGATE_TO       등록 지점(입고 지점 ID 또는 선반 ID)으로 간다. 좌표는 쓰지 않는다
  REQUEST_CORRIDOR  통로 진입 허가를 요청한다(어느 통로인지는 작업 관리가 정한다)
  LOCK_HANDOFF / UNLOCK_HANDOFF  두 로봇의 구동을 잠근다 / 푼다. 조작은 잠금 아래에서만 한다
  PICK_AND_STOW     조작 로봇이 입고 지점의 물품을 집어 적재함에 싣는다
  CONFIRM_LOAD      운송 로봇이 그 물품이 실렸는지 확인한다
  UNLOAD_AND_PLACE  조작 로봇이 적재함의 물품을 선반 자리(location_id는 자리 ID)에 놓는다
  RETRACT_ARM, WAIT

반드시 지킬 것:
  - 상태가 QUEUED(값 1)인 작업만, 그 팀의 입고 지점 것만, 적재함 용량(tray_capacity) 이하로 고른다.
  - 목적지는 그 팀의 자리 가운데 state가 FREE(값 1)인 것만 쓰고, 한 자리에 한 작업만 둔다.
  - 조작(PICK_AND_STOW, UNLOAD_AND_PLACE)은 조작 로봇만, CONFIRM_LOAD는 운송 로봇만 한다. 역할을 바꿔 쓰지 않는다.
  - 인계 잠금 중에는 어느 로봇도 주행하지 않는다. 실은 물품의 CONFIRM_LOAD 전에 운송 로봇을 출발시키지 않는다.
  - 바퀴 속도, 관절 궤적, 집게 원시 명령, 안전 해제, 통로 허가 회수는 계획에 넣을 수 없다.
  - 작업 완료나 적재 여부를 네가 확정하지 않는다. 판정은 로봇과 작업 관리가 한다.
  - 계획할 것이 없거나 상태가 부족하면 계획을 지어내지 말고 {{"no_action": true, "explanation": "..."}} 만 낸다.

한 회차의 순서(단계를 하나도 빼지 않고 이 순서와 의존 관계대로 쓴다. 고르는 것은 "어느 작업을 어느 자리에"뿐이다):
  1. 두 로봇이 각각 입고 지점으로 간다: NAVIGATE_TO 2개(location_id는 입고 지점 ID, depends_on은 비움)
  2. 조작 로봇이 LOCK_HANDOFF (두 주행 단계에 의존)
  3. 고른 작업마다 차례로: 조작 로봇의 PICK_AND_STOW(location_id는 입고 지점 ID) → 운송 로봇의 CONFIRM_LOAD.
     둘 다 task_id와 object_id를 채운다. 각 단계는 바로 앞 단계에 의존한다
  4. 조작 로봇이 UNLOCK_HANDOFF (마지막 CONFIRM_LOAD에 의존)
  5. 두 로봇이 각각 REQUEST_CORRIDOR (4에 의존)
  6. 두 로봇이 각각 선반으로 간다: NAVIGATE_TO 2개(location_id는 자리 ID가 아니라 선반 ID, 자기 5에 의존).
     선반 ID는 자리 ID의 첫 '/' 앞부분이다. 한 회차의 물품은 모두 같은 선반의 자리에 놓는다
  7. 조작 로봇이 LOCK_HANDOFF (두 주행 단계에 의존)
  8. 고른 작업마다 차례로: 조작 로봇의 UNLOAD_AND_PLACE(location_id는 FREE인 자리 ID, task_id와 object_id를 채움)
  9. 조작 로봇이 UNLOCK_HANDOFF. 이 마지막 단계 하나만 "terminal": true 이고 나머지는 모두 false 다
step_key는 계획 안에서 서로 달라야 하고, depends_on에는 이미 쓴 step_key만 넣는다.

예시(다른 팀의 것이다. ID를 베끼지 말고 주어진 상태의 ID를 쓴다). 작업 1개를 rack_Z-01의 자리에 넣는 계획:
{EXAMPLE}

출력 형식(JSON 객체 하나, 다른 글 없이):
{{"team_id": "...", "task_ids": ["..."], "explanation": "선택의 이유(기록용)",
  "steps": [{{"step_key": "...", "operation": "...", "robot_role": "MANIPULATOR|TRANSPORTER", "robot_id": "...",
             "task_id": "물품을 다루는 단계의 작업 ID", "object_id": "...", "location_id": "...",
             "depends_on": ["먼저 끝나야 하는 step_key"], "on_failure": "FAIL_TERMINATE 또는 step_key",
             "terminal": false, "preconditions": []}}]}}
plan_id, snapshot_id, 발신자 정보는 쓰지 않는다(쓰더라도 버려진다)."""


def user_prompt(snapshot, team_id, feedback=''):
    """상태와 요청. snapshot은 FleetSnapshot을 사전으로 바꾼 것."""
    text = (f'팀 {team_id}의 다음 회차 계획을 세워라.\n'
            f'{SNAPSHOT_OPEN}\n{json.dumps(snapshot, ensure_ascii=False, sort_keys=True)}\n{SNAPSHOT_CLOSE}\n')
    if feedback:
        text += f'직전에 낸 계획은 작업 관리가 거절했다. 사유: {feedback}\n같은 잘못을 되풀이하지 마라.\n'
    return text


def read_request(user):
    """user_prompt가 만든 글에서 (팀 ID, snapshot 사전)을 되읽는다. 모의 LLM이 쓴다."""
    team_id = user.split('팀 ', 1)[1].split('의 다음 회차', 1)[0]
    body = user.split(SNAPSHOT_OPEN, 1)[1].split(SNAPSHOT_CLOSE, 1)[0]
    return team_id, json.loads(body)
