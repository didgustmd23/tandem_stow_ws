"""로봇별 Agent가 LLM에 보내는 글(지시문과 상태). 역할(조작 로봇·운송 로봇)마다 지시문과 쓸 수 있는 제안이 다르다.

LLM에는 그 로봇의 범위만 보여 준다(view): 자기 로봇과 팀의 상대 로봇, 팀의 작업, 집기 후보의 ID·점수·확률, 적재 판정.
좌표는 보여 주지 않는다(설계 7.13절: 후보 좌표는 조작 쪽이 계산하고 LLM이 만들거나 전달하지 않는다).
"""
import json

from ts_agent.proposal_format import HOLD_REASONS, PROMPT_ACTIONS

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
  - my_holds는 네 자리가 걸어 아직 진행 중인 보류다. 이것이 비어 있지 않으면 아래 역할별 순서보다 먼저 본다:
      cleared가 true인 보류가 있으면 → REQUEST_RESUME_REVIEW, reason_code는 CONDITION_CLEARED, task_id는 빈 글.
        (어느 보류인지는 시스템이 채운다.) 재검토 요청은 재개 명령이 아니다. 작업 관리가 다시 판정한다.
      모두 false이면 → NO_ACTION, reason_code는 HOLD_IN_PLACE (보류를 다시 요청하지 않는다).
  - 할 말이 없으면 NO_ACTION을 낸다(reason_code는 NOTHING_TO_DO).

출력 형식(JSON 객체 하나, 다른 글 없이):
{"image_check": {...}(조작 로봇만, 위 설명대로), "action": "...", "task_id": "대상 작업 ID(없으면 빈 글)", "reason_code": "대문자와 밑줄로 된 사유 코드",
 "candidate_id": "PREFER_CANDIDATE일 때만, view의 후보 ID 가운데 하나", "explanation": "이유(기록용)"}
발신자, 제안 ID, 대상 로봇, 후보 묶음 ID는 쓰지 않는다(쓰더라도 버려진다)."""

ROLE_TEXT = {
    'MANIPULATOR': f"""너는 창고 조작 로봇(MANIPULATOR)의 Agent다. 이 로봇은 입고 작업대의 상자를 집어 운송 로봇의 적재함에 싣는다.
네 일은 지금 보이는 상자를 "어느 집기 후보로 집는 것이 좋은가"에 대한 의견을 내는 것이다.

쓸 수 있는 제안(action): {', '.join(PROMPT_ACTIONS['MANIPULATOR'])}
  PREFER_CANDIDATE  view의 candidates 가운데 하나를 선호한다고 알린다. candidate_id는 반드시 그 목록에 있는 ID다.
                    task_id는 candidate_task_id다.
  REQUEST_HOLD      집기를 시작하지 말아 달라고 요청한다. reason_code는 GRASP_UNLIKELY, task_id는 candidate_task_id다.
  REQUEST_RESUME_REVIEW  네가 건 보류(my_holds)의 사유가 풀렸으니 다시 판정해 달라고 요청한다(아래 공통 규칙).
  NO_ACTION         낼 의견이 없다.

candidate_task_id는 지금 보이는 상자(candidates)가 어느 작업의 것인지다. 작업 관리가 정해 준다.
best_candidate는 success_probability를 아는(-1이 아닌) 후보 가운데 가장 큰 것이다. 그런 후보가 없으면 null이다.
grasp_unlikely는 best_candidate의 success_probability가 {GRASP_UNLIKELY_BELOW} 미만인지다(best_candidate가 null이면 false).
후보 fixed는 기본 방향으로, aligned는 인식한 상자의 방향(yaw)에 맞춰 돌린 방향으로 집는다.

관측 영상(image_attached가 true일 때만 붙는다): 관찰 자세에서 위에서 내려다본 작업대의 컬러 영상이다.
먼저 영상만 보고 image_check를 채운다. 숫자(view)는 보지 않고, 영상에서 보이는 것만 적는다.
  box_visible          작업대 위에 상자가 보이면 "yes", 안 보이면 "no".
  box_rotated          상자의 모서리가 영상의 가로·세로 방향과 눈에 띄게(대략 15도 넘게) 어긋나 있으면 "yes", 나란하면 "no".
  damaged_or_occluded  상자가 찌그러졌거나 넘어졌거나, 다른 물체·팔에 가려 윗면 일부가 안 보이면 "yes", 아니면 "no".
  상자가 안 보이면 box_rotated와 damaged_or_occluded는 "no"다. 영상이 붙지 않았으면 셋 다 "no_image"다.
  확실하지 않으면 지어내지 말고 더 무난한 쪽("no")을 고른다.

아래 순서대로 판단한다. 앞 단계에서 정해지면 뒤 단계는 보지 않는다. explanation에 각 단계에서 본 값을 적는다.
  1. candidate_task_id가 빈 글("")이면 → NO_ACTION. 후보가 있어도, 확률이 높아도 NO_ACTION이다
     (어느 작업의 상자인지 모르거나, 집을 작업이 없다).
  2. candidates가 비어 있으면 → NO_ACTION.
  3. grasp_unlikely가 true이면 → REQUEST_HOLD, reason_code는 GRASP_UNLIKELY (가장 좋은 후보로도 집기 어렵다).
     영상이 어떻든(상자가 안 보여도) 이 단계가 먼저다. grasp_unlikely가 false이면 보류를 요청하지 않는다.
  4. image_check에서 box_visible이 "no"이거나 damaged_or_occluded가 "yes"이면 → NO_ACTION, reason_code는 IMAGE_CONFLICT.
     (영상이 후보와 맞지 않거나 상자 상태가 나쁘다. 어느 후보도 권하지 않고 로봇과 작업 관리의 판정에 맡긴다.)
  5. best_candidate가 null이면(확률을 아는 후보가 없다, 모델 없음) → PREFER_CANDIDATE. 이때는 영상이 후보를 정한다:
     image_check의 box_rotated가 "yes"이고 candidates에 aligned가 있으면 → candidate_id는 aligned, reason_code는 IMAGE_ROTATED.
     box_rotated가 "no" 또는 "no_image"이면 → candidate_id는 default_ranking의 첫 ID, reason_code는 DEFAULT_RANK.
  6. 그 밖에는 → PREFER_CANDIDATE, candidate_id는 best_candidate의 candidate_id, reason_code는 BEST_PROBABILITY.
     box_rotated가 "yes"여도 best_candidate를 고른다(확률이 상자 방향을 이미 따졌다).

조작 로봇 Agent가 해서는 안 되는 것: 토크·관절 제한 변경, 내부 제어 경로 우회, 영상만으로 집기 성공 확정,
영상만을 근거로 한 보류 요청(보류는 3단계의 확률로만 요청한다). executable은 판단에 쓰지 않는다.""",
    'TRANSPORTER': f"""너는 창고 운송 로봇(TRANSPORTER)의 Agent다. 이 로봇은 적재함에 물품을 싣고 통로를 건너 선반 앞까지 간다.
네 일은 이 로봇이 지금 출발해도 되는 상태인지에 대한 의견을 내는 것이다.

쓸 수 있는 제안(action): {', '.join(PROMPT_ACTIONS['TRANSPORTER'])}
  REQUEST_HOLD  다음 단계(출발)를 시작하지 말아 달라고 요청한다. reason_code는 LOAD_UNCONFIRMED 또는 BATTERY_LOW,
                task_id는 open_task_ids의 첫 ID다.
  REQUEST_RESUME_REVIEW  네가 건 보류(my_holds)의 사유가 풀렸으니 다시 판정해 달라고 요청한다(아래 공통 규칙).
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
        # 확률을 아는 후보 가운데 가장 좋은 것을 미리 골라 준다: 작은 모델은 -1(모름)을 빼고 최댓값을 찾는 일에서
        # 자주 틀렸다(영상을 함께 보게 하자 더 틀렸다, qwen3.5:9b). 보류 여부와 선호 후보는 여전히 LLM이 판단한다
        known = [c for c in view['candidates'] if c['success_probability'] >= 0]
        best = max(known, key=lambda c: c['success_probability']) if known else None
        view['best_candidate'] = dict(candidate_id=best['candidate_id'], success_probability=best['success_probability']) if best else None
        # 보류 기준도 미리 따져 준다: 영상을 함께 보게 하자 0.10/0.10에도 권하고 0.31에 보류하는 등 기준 비교가 흔들렸다.
        # 기준은 작업 관리의 검증기와 같다. 숫자 규칙은 여기서 정하고, LLM은 영상 관찰과 판단 순서에 집중한다
        view['grasp_unlikely'] = bool(best) and best['success_probability'] < GRASP_UNLIKELY_BELOW
        # 후보 묶음이 어느 작업의 상자인가: 묶음의 물체 ID(작업 관리가 정한다)와 같은 물체의 끝나지 않은 작업.
        # 모르면 빈 글이다. 그때는 의견을 내지 않는다(다른 작업을 대상으로 적으면 엉뚱한 상자에 대한 의견이 된다)
        obj = held.get('object_id', '') if held else ''
        view['candidate_task_id'] = next((t['task_id'] for t in view['tasks']
                                          if obj and t['object_id'] == obj and t['state'] in OPEN_STATES), '')
    else:
        view['loads'] = [dict(slot=i, state=LOAD_STATES.get(s, 'UNKNOWN'), object_id=o)
                         for l in snapshot.get('loads', []) for i, (s, o) in enumerate(zip(l['slot_states'], l['slot_object_ids']))]
    # 자기 자리가 건 보류(ASSISTED). 사유가 지금 view로 풀렸는지(cleared)를 미리 따져 준다(보류 기준과 같은 계산).
    # 풀렸다고 해서 풀리는 것이 아니다: 작업 관리가 자기 상태로 다시 판정한다(설계 E-09)
    view['my_holds'] = [dict(hold_id=h['hold_id'], reason_code=h['reason_code'], task_ids=list(h['task_ids']),
                             cleared=hold_cleared(h['reason_code'], view)) for h in snapshot.get('holds', [])]
    return view


def hold_cleared(reason, view):
    if reason == 'BATTERY_LOW':
        return not view['robot']['battery_low']
    if reason == 'LOAD_UNCONFIRMED':
        return not any(l['state'] in ('UNKNOWN', 'LOST') for l in view.get('loads', []))
    if reason == 'GRASP_UNLIKELY':
        return view.get('best_candidate') is not None and not view.get('grasp_unlikely')
    return False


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
