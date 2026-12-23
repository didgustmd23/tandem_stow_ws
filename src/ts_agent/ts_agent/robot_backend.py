"""로봇별 Agent의 추론 백엔드. 중앙 Agent와 같은 틀(backend.Backend)이고, 답이 계획이 아니라 제안 하나라는 점만 다르다.

  mock    모의 LLM: view를 읽어 정해진 정책으로 제안을 만든다. 추론 품질을 흉내 내지 않는다. fault로 일부러 잘못된 답을 낸다
  ollama  Ollama의 로컬 LLM(backend.OllamaBackend). 답을 그 역할의 제안 스키마로 묶는다.
          조작 로봇은 관측 영상을 함께 보낸다(영상을 읽는 모델이어야 한다. 기본 qwen3.5:9b는 읽는다)
"""
import json

from ts_agent.backend import Backend, OllamaBackend, pretend_inference
from ts_agent.proposal_format import HOLD_REASONS, IMAGE_CHECKS, IMAGE_VALUES, PROMPT_ACTIONS
from ts_agent.robot_prompts import GRASP_UNLIKELY_BELOW, open_task_ids, read_request


def proposal_schema(role):
    """답의 JSON 스키마. 그 역할이 낼 수 있는 제안 종류만 쓸 수 있다. 결론(action)은 근거를 다 본 뒤에 적게 맨 끝에 둔다
    (중앙 Agent에서 결론을 맨 앞에 두었더니 따져 보기 전에 적고 말았다).
    조작 로봇은 영상 관찰(image_check)을 맨 앞에 둔다: 숫자를 따지기 전에 영상에서 본 것부터 적게 한다
    (관찰을 따로 묻지 않았더니 영상을 정확히 묘사하고도 판단에는 쓰지 않았다, qwen3.5:9b)."""
    text = {'type': 'string'}
    properties = {'explanation': text, 'task_id': text, 'candidate_id': text, 'reason_code': text,
                  'action': {'type': 'string', 'enum': list(PROMPT_ACTIONS[role])}}
    required = ['explanation', 'task_id', 'candidate_id', 'reason_code', 'action']
    if role == 'MANIPULATOR':
        check = {'type': 'object', 'properties': {k: {'type': 'string', 'enum': list(IMAGE_VALUES)} for k in IMAGE_CHECKS},
                 'required': list(IMAGE_CHECKS)}
        properties = {'image_check': check, **properties}
        required = ['image_check'] + required
    return {'type': 'object', 'properties': properties, 'required': required}


class MockRobotBackend(Backend):
    """모의 LLM(로봇별).

    policy (조작 로봇)
      best     성공 확률이 가장 높은 후보를 고른다. 가장 높은 것도 기준 미만이면 보류를 요청한다
      default  기본 순위의 첫 후보를 고른다(조작 쪽이 의견 없이 고를 것과 같다)
    seen (조작 로봇) 영상이 붙어 왔을 때 "보았다"고 할 관찰(image_check). 모의 LLM은 영상을 보지 못하므로 시험이 정해 준다.
      비우면 정상 장면(상자가 보이고, 돌아가지 않았고, 상하지 않았다)으로 본다. 영상이 없으면 모두 no_image다
    운송 로봇은 정책이 하나다: 적재가 불명확하면, 아니면 저전력이면 보류를 요청하고, 둘 다 아니면 NO_ACTION.

    fault
      ''           정상
      malformed    JSON이 아닌 글                     → 어댑터가 버린다(FALLBACK)
      slow         delay_s 만큼 늦게 답한다            → 어댑터의 시간 제한에 걸린다(FALLBACK)
      other_tool   그 역할이 낼 수 없는 제안 종류       → 어댑터가 버린다(FALLBACK)
      invented     후보 목록에 없는 후보를 고른다       → 작업 관리가 거절(EVIDENCE_MISMATCH)
      no_evidence  상태가 뒷받침하지 않는 보류를 요청한다 → 작업 관리가 거절(EVIDENCE_MISMATCH)
      spoof        발신자·대상 로봇을 써 넣는다         → 어댑터가 그 필드를 버린다(제안 자체는 정상)
    """

    def __init__(self, role, policy='best', fault='', delay_s=0.0, busy=False, seen=None):
        self.role, self.policy, self.fault, self.delay_s, self.busy = role, policy, fault, float(delay_s), bool(busy)
        self.seen = dict(seen or dict(box_visible='yes', box_rotated='no', damaged_or_occluded='no'))
        self.model_id = f'mock:{role.lower()}:{policy}' + (f'+{fault}' if fault else '')
        self.last_images = 0

    def decide(self, view):
        tasks = open_task_ids(view)
        nothing = dict(action='NO_ACTION', task_id='', reason_code='NOTHING_TO_DO', candidate_id='', explanation='낼 의견이 없다')
        if view.get('my_holds'):
            # 지시문의 공통 규칙: 자기 보류가 있으면 그것이 먼저다
            if self.role == 'MANIPULATOR':
                nothing = dict(nothing, image_check=self.seen if view.get('image_attached') else dict.fromkeys(IMAGE_CHECKS, 'no_image'))
            done = next((h for h in view['my_holds'] if h['cleared']), None)
            if done:
                return dict(nothing, action='REQUEST_RESUME_REVIEW', reason_code='CONDITION_CLEARED',
                            explanation=f'보류 {done["hold_id"]}의 사유({done["reason_code"]})가 지금 상태에서 풀렸다')
            return dict(nothing, reason_code='HOLD_IN_PLACE', explanation='건 보류의 사유가 아직 남아 있다')
        if self.role == 'TRANSPORTER':
            if not tasks:
                return nothing
            if not view.get('handover_locked') and any(l['state'] in ('UNKNOWN', 'LOST') for l in view.get('loads', [])):
                return dict(action='REQUEST_HOLD', task_id=tasks[0], reason_code='LOAD_UNCONFIRMED', candidate_id='',
                            explanation='적재함의 자리 상태가 확인되지 않았다')
            if view['robot']['battery_low']:
                return dict(action='REQUEST_HOLD', task_id=tasks[0], reason_code='BATTERY_LOW', candidate_id='',
                            explanation=f'잔량 {view["robot"]["battery_percent"]}%')
            return nothing
        # 지시문의 판단 순서(robot_prompts.ROLE_TEXT['MANIPULATOR'])와 같다
        seen = self.seen if view.get('image_attached') else dict.fromkeys(IMAGE_CHECKS, 'no_image')
        nothing = dict(nothing, image_check=seen)
        candidates, target = view.get('candidates', []), view.get('candidate_task_id', '')
        if not candidates or not target:
            return nothing
        known = [c for c in candidates if c['success_probability'] >= 0]
        best = max(known, key=lambda c: c['success_probability']) if known else None
        if self.policy != 'default' and best and best['success_probability'] < GRASP_UNLIKELY_BELOW:
            return dict(action='REQUEST_HOLD', task_id=target, reason_code='GRASP_UNLIKELY', candidate_id='', image_check=seen,
                        explanation=f'가장 좋은 후보({best["candidate_id"]})의 성공 확률이 {best["success_probability"]:.2f}다')
        if seen['box_visible'] == 'no' or seen['damaged_or_occluded'] == 'yes':
            return dict(nothing, reason_code='IMAGE_CONFLICT', explanation='영상의 상자가 후보와 맞지 않거나 상태가 나쁘다')
        if self.policy == 'default' or not known:
            ids = [c['candidate_id'] for c in candidates]
            if seen['box_rotated'] == 'yes' and 'aligned' in ids:
                return dict(action='PREFER_CANDIDATE', task_id=target, reason_code='IMAGE_ROTATED', candidate_id='aligned',
                            image_check=seen, explanation='영상의 상자가 돌아가 있다')
            return dict(action='PREFER_CANDIDATE', task_id=target, reason_code='DEFAULT_RANK', image_check=seen,
                        candidate_id=view['default_ranking'][0], explanation='기본 순위의 첫 후보')
        return dict(action='PREFER_CANDIDATE', task_id=target, reason_code='BEST_PROBABILITY', candidate_id=best['candidate_id'],
                    image_check=seen, explanation=f'성공 확률 {best["success_probability"]:.2f}로 가장 높다')

    def complete(self, system, user, images=None):
        self.last_images = len(images or [])          # 영상은 보지 않는다. 붙어 왔는지만 남긴다(어댑터 시험용)
        pretend_inference(self.delay_s, self.busy)
        if self.fault == 'malformed':
            return '이 상자는 왼쪽에서 집는 편이 좋겠습니다.'
        view = read_request(user)
        out = self.decide(view)
        tasks = open_task_ids(view)
        if self.fault == 'other_tool':
            out = dict(out, action='ASSIGN_TASK', reason_code='TAKE_OVER')
        elif self.fault == 'invented':
            out = dict(action='PREFER_CANDIDATE', task_id=view.get('candidate_task_id') or (tasks[0] if tasks else ''),
                       reason_code='BEST_PROBABILITY',
                       candidate_id='top_grasp_fast', explanation='더 빠른 집기')
        elif self.fault == 'no_evidence':
            out = dict(action='REQUEST_HOLD', task_id=tasks[0] if tasks else '', reason_code=HOLD_REASONS[self.role][0],
                       candidate_id='', explanation='멈추는 편이 안전해 보인다')
        elif self.fault == 'spoof':
            out = dict(out, sender_agent_id='agent_central', target_robot_id='robot_9', proposal_id='prop-approved',
                       snapshot_id=999999)
        return json.dumps(out, ensure_ascii=False)


def make_robot_backend(name, role, **options):
    if name == 'mock':
        return MockRobotBackend(role, **options)
    if name == 'ollama':
        return OllamaBackend(schema=proposal_schema(role), max_tokens=400, **options)
    raise ValueError(f'모르는 추론 백엔드 {name!r}. 쓸 수 있는 것: mock, ollama')
