"""로봇별 Agent가 LLM에 보내는 글(지시문과 상태). 역할(조작 로봇·운송 로봇)마다 지시문과 쓸 수 있는 제안이 다르다.

LLM에는 그 로봇의 범위만 보여 준다(view): 자기 로봇과 팀의 상대 로봇, 팀의 작업, 집기 후보의 ID·점수·확률, 적재 판정.
좌표는 보여 주지 않는다(설계 7.13절: 후보 좌표는 조작 쪽이 계산하고 LLM이 만들거나 전달하지 않는다).
"""
import json

from ts_agent.proposal_format import HOLD_REASONS, ROLE_ACTIONS

VIEW_OPEN, VIEW_CLOSE = '<view>', '</view>'
TASK_STATES = {1: 'QUEUED', 2: 'ASSIGNED', 3: 'RUNNING', 4: 'COMPLETED', 5: 'FAILED', 6: 'CANCELED', 7: 'RETRY_PENDING'}
LOAD_STATES = {1: 'STOWED', 2: 'EMPTY', 3: 'UNKNOWN', 4: 'LOST'}
OPEN_STATES = ('QUEUED', 'ASSIGNED', 'RUNNING', 'RETRY_PENDING')
GRASP_UNLIKELY_BELOW = 0.30          # 작업 관리의 검증기와 같은 기준(proposal_validator.py)

COMMON = """공통으로 지킬 것:
  - 주어진 상태(view)만 근거로 삼는다. 상태에 없는 것을 지어내지 않는다.
  - 낼 수 있는 것은 의견 하나뿐이다. 전체 계획, 작업 배정, 다른 로봇에 대한 제안은 낼 수 없다.
  - 작업 완료, 물품 보유, 적재 여부를 네가 확정하지 않는다. 판정은 로봇과 작업 관리가 한다.
  - 안전 보류를 무시하거나 풀라고 하지 않는다. 좌표, 속도, 관절, 집게의 원시 명령을 쓰지 않는다.
  - 할 말이 없으면 NO_ACTION을 낸다(reason_code는 NOTHING_TO_DO).

출력 형식(JSON 객체 하나, 다른 글 없이):
{"action": "...", "task_id": "대상 작업 ID(없으면 빈 글)", "reason_code": "대문자와 밑줄로 된 사유 코드",
 "candidate_id": "PREFER_CANDIDATE일 때만, view의 후보 ID 가운데 하나", "explanation": "이유(기록용)"}
발신자, 제안 ID, 대상 로봇, 후보 묶음 ID는 쓰지 않는다(쓰더라도 버려진다)."""

ROLE_TEXT = {
    'MANIPULATOR': f"""너는 창고 조작 로봇(MANIPULATOR)의 Agent다. 이 로봇은 입고 작업대의 상자를 집어 운송 로봇의 적재함에 싣는다.
네 일은 지금 보이는 상자를 "어느 집기 후보로 집는 것이 좋은가"에 대한 의견을 내는 것이다.

쓸 수 있는 제안(action): {', '.join(ROLE_ACTIONS['MANIPULATOR'])}
  PREFER_CANDIDATE  view의 candidates 가운데 하나를 선호한다고 알린다. candidate_id는 반드시 그 목록에 있는 ID다.
                    task_id는 candidate_task_id다.
  REQUEST_HOLD      집기를 시작하지 말아 달라고 요청한다. reason_code는 GRASP_UNLIKELY, task_id는 candidate_task_id다.
  NO_ACTION         낼 의견이 없다.

candidate_task_id는 지금 보이는 상자(candidates)가 어느 작업의 것인지다. 작업 관리가 정해 준다.

아래 순서대로 판단한다. 앞 단계에서 정해지면 뒤 단계는 보지 않는다. explanation에 각 단계에서 본 값을 적는다.
  1. candidate_task_id가 빈 글("")이면 → NO_ACTION. 후보가 있어도, 확률이 높아도 NO_ACTION이다
     (어느 작업의 상자인지 모르거나, 집을 작업이 없다).
  2. candidates가 비어 있으면 → NO_ACTION.
  3. candidates의 success_probability가 모두 -1이면(모델 없음) → PREFER_CANDIDATE,
     candidate_id는 default_ranking의 첫 ID, reason_code는 DEFAULT_RANK.
  4. candidates의 success_probability 가운데 가장 큰 값을 찾는다.
     그 값이 {GRASP_UNLIKELY_BELOW} 미만이면 → REQUEST_HOLD (가장 좋은 후보로도 집기 어렵다).
     그 값이 {GRASP_UNLIKELY_BELOW} 이상이면 → PREFER_CANDIDATE, candidate_id는 그 값을 가진 후보의 ID, reason_code는 BEST_PROBABILITY.
     executable이나 rule_score, default_ranking은 이 단계에서 보지 않는다. 확률만 견준다.

조작 로봇 Agent가 해서는 안 되는 것: 토크·관절 제한 변경, 내부 제어 경로 우회, 영상만으로 집기 성공 확정.
executable이 false인 후보는 로봇이 지금은 실행하지 못한다. 그래도 의견으로 고를 수는 있다.""",
    'TRANSPORTER': f"""너는 창고 운송 로봇(TRANSPORTER)의 Agent다. 이 로봇은 적재함에 물품을 싣고 통로를 건너 선반 앞까지 간다.
네 일은 이 로봇이 지금 출발해도 되는 상태인지에 대한 의견을 내는 것이다.

쓸 수 있는 제안(action): {', '.join(ROLE_ACTIONS['TRANSPORTER'])}
  REQUEST_HOLD  다음 단계(출발)를 시작하지 말아 달라고 요청한다. reason_code는 LOAD_UNCONFIRMED 또는 BATTERY_LOW,
                task_id는 open_task_ids의 첫 ID다.
  NO_ACTION     낼 의견이 없다.

아래 순서대로 판단한다. 앞 단계에서 정해지면 뒤 단계는 보지 않는다. explanation에 각 단계에서 본 값을 적는다.
  1. open_task_ids가 빈 목록([])이면 → NO_ACTION.
     (작업이 모두 끝났으면 저전력이든 적재가 불명확하든 요청할 것이 없다.)
  2. handover_locked가 false이고, loads 가운데 state가 정확히 "UNKNOWN" 또는 "LOST"인 자리가 하나라도 있으면
     → REQUEST_HOLD, reason_code는 LOAD_UNCONFIRMED.
     handover_locked가 true이면(싣거나 내리는 중) 적재 판정은 아직 확정 전이다. 이 단계에 해당하지 않는다.
     "STOWED"(실려 있음이 확인됨)와 "EMPTY"(비어 있음이 확인됨)는 정상이다. 이 둘뿐이면 이 단계에 해당하지 않는다.
     (저전력이기도 하더라도 이쪽이 먼저다.)
  3. robot의 battery_low가 true이면 → REQUEST_HOLD, reason_code는 BATTERY_LOW.
     (battery_percent의 숫자로 판단하지 않는다. battery_low가 false면 저전력이 아니다.)
  4. 그 밖에는 → NO_ACTION.

운송 로봇 Agent가 해서는 안 되는 것: 적재가 불명확한 상태의 출발, 허가 없는 통로 진입, 운반 중 임의 하역.
집기 후보에 대한 의견은 조작 로봇 Agent의 일이다. 너는 낼 수 없다.""",
}


def system_prompt(role):
    return ROLE_TEXT[role] + '\n\n' + COMMON


def robot_view(snapshot, robot_id):
    """그 로봇 범위의 snapshot(사전)에서 LLM에 보여 줄 것만 추린다. 좌표와 발신·식별용 값은 뺀다."""
    me = next(r for r in snapshot['robots'] if r['robot_id'] == robot_id)
    view = dict(
        robot=dict(robot_id=robot_id, role=me['role'], availability=me['availability'], fault_reason=me['fault_reason'],
                   battery_percent=round(me['battery_percent'], 1), battery_low=me['battery_low']),
        partner=[dict(robot_id=r['robot_id'], role=r['role'], availability=r['availability'])
                 for r in snapshot['robots'] if r['robot_id'] != robot_id],
        tasks=[dict(task_id=t['task_id'], object_id=t['object_id'], state=TASK_STATES.get(t['state'], 'UNKNOWN'))
               for t in snapshot['tasks']],
        missing=list(snapshot.get('missing_sources', [])),
        handover_locked=any(t.get('handover_locked') for t in snapshot['teams'] if t['team_id'] == me['team_id']))
    # 끝나지 않은 작업의 ID를 따로 추려 준다: 작은 모델은 작업 상태를 따져 보는 단계를 건너뛰곤 했다(qwen3.5:9b)
    view['open_task_ids'] = [t['task_id'] for t in view['tasks'] if t['state'] in OPEN_STATES]
    if me['role'] == 'MANIPULATOR':
        held = next((s for s in snapshot.get('candidate_sets', []) if s.get('valid')), None)
        view['candidates'] = [dict(candidate_id=c['candidate_id'], executable=c['executable'], rule_score=round(c['rule_score'], 2),
                                   success_probability=round(c['success_probability'], 3)) for c in held['candidates']] if held else []
        view['default_ranking'] = list(held['default_ranking']) if held else []
        # 후보 묶음이 어느 작업의 상자인가: 묶음의 물체 ID(작업 관리가 정한다)와 같은 물체의 끝나지 않은 작업.
        # 모르면 빈 글이다. 그때는 의견을 내지 않는다(다른 작업을 대상으로 적으면 엉뚱한 상자에 대한 의견이 된다)
        obj = held.get('object_id', '') if held else ''
        view['candidate_task_id'] = next((t['task_id'] for t in view['tasks']
                                          if obj and t['object_id'] == obj and t['state'] in OPEN_STATES), '')
    else:
        view['loads'] = [dict(slot=i, state=LOAD_STATES.get(s, 'UNKNOWN'), object_id=o)
                         for l in snapshot.get('loads', []) for i, (s, o) in enumerate(zip(l['slot_states'], l['slot_object_ids']))]
    return view


def user_prompt(view, feedback=''):
    text = (f'로봇 {view["robot"]["robot_id"]}의 지금 상태다. 의견 하나를 내라.\n'
            f'{VIEW_OPEN}\n{json.dumps(view, ensure_ascii=False, sort_keys=True)}\n{VIEW_CLOSE}\n')
    if feedback:
        text += f'직전에 낸 제안은 작업 관리가 거절했다. 사유: {feedback}\n같은 잘못을 되풀이하지 마라.\n'
    return text


def read_request(user):
    """user_prompt가 만든 글에서 view 사전을 되읽는다. 모의 LLM이 쓴다."""
    return json.loads(user.split(VIEW_OPEN, 1)[1].split(VIEW_CLOSE, 1)[0])


def open_task_ids(view):
    return list(view['open_task_ids'])
