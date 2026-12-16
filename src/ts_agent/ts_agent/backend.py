"""추론 백엔드: 지시문과 상태 글을 받아 LLM의 답(글)을 돌려준다.

중앙 Agent는 Backend 하나만 안다. 어떤 모델을 쓰는지는 여기서 갈아 끼운다(설계 5.4절: 모델·프롬프트·도구 스키마를
교체 가능하게 둔다). 새 백엔드는 Backend를 상속해 complete()를 채우고 BACKENDS에 이름을 올리면 된다.

지금 있는 것은 모의 LLM(mock)과 Ollama의 로컬 LLM(ollama)이다. 둘 다 상태를 PC 밖으로 보내지 않는다.
외부 API를 붙일 때는 무엇을 밖으로 보내는지(상태의 어느 필드)부터 정해야 한다.
"""
import json
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request

from ts_agent.plan_format import FAIL_TERMINATE, OPERATIONS, ROLES
from ts_agent.prompts import read_request

QUEUED, FREE = 1, 1

# 추론 시간 흉내(부하 측정용, docs/agent.md "4대로 넓히는 조건"의 6): 코어 하나를 delay_s 동안 바쁘게 돌리는 별도 프로세스.
# 같은 PC에서 CPU로 추론하는 경우의 비관적 근사다(실제 LLM 서버도 Agent 노드 밖의 프로세스다)
BUSY = '''import sys, time
end = time.monotonic() + float(sys.argv[1])
while time.monotonic() < end:
    pass
'''


def pretend_inference(delay_s, busy=False):
    """모의 LLM의 응답 지연. busy가 아니면 잠만 잔다(다른 컴퓨터의 추론 서버를 기다리는 것과 같다)."""
    if delay_s <= 0:
        return
    if busy:
        subprocess.run([sys.executable, '-c', BUSY, str(delay_s)], check=False)
    else:
        time.sleep(delay_s)


class Backend:
    model_id = 'none'

    def complete(self, system, user, images=None):
        """지시문(system)과 요청(user)을 받아 답의 글을 돌려준다. 실패하면 예외를 던진다.
        images: 요청에 붙이는 영상(base64 JPEG 글의 목록). 영상을 읽지 못하는 백엔드는 무시한다."""
        raise NotImplementedError


class MockBackend(Backend):
    """모의 LLM: 요청에 든 상태를 읽어 정해진 정책으로 계획을 만들고, LLM처럼 글(JSON)로 답한다.

    추론 품질을 흉내 내려는 것이 아니다. 계획 형식, 작업 관리의 검증, 거절·격리 흐름을 실제 모델 없이
    끝까지 시험하려는 것이다. fault를 주면 일부러 잘못된 답을 낸다.

    policy
      rule       작업 관리의 규칙과 같다: 빈 자리가 있는 첫 선반에, 자리 번호 순서대로
      last_rack  빈 자리가 있는 마지막 선반을 고른다(규칙과 다른 계획이 어떻게 기록되는지 보려는 것)
    fault
      ''            정상
      malformed     JSON이 아닌 글              → 어댑터가 버린다(FALLBACK)
      wheel         허용되지 않은 동작을 넣는다  → 어댑터가 버린다(FALLBACK)
      slow          delay_s 만큼 늦게 답한다     → 어댑터의 시간 제한에 걸린다(FALLBACK)
      role_swap     싣기를 운송 로봇에게 시킨다  → 작업 관리가 거절(PERMISSION_DENIED)
      other_slot    다른 팀의 자리에 놓는다      → 작업 관리가 거절(TARGET_OUT_OF_SCOPE)
      no_confirm    적재 확인 없이 출발시킨다    → 작업 관리가 거절(PERMISSION_DENIED)
      spoof         발신자·plan_id를 써 넣는다   → 어댑터가 그 필드를 버린다(계획 자체는 정상)
    delay_s, busy   응답 지연(초)과 그동안 코어 하나를 쓰는지(pretend_inference). 부하 측정에 쓴다
    """

    def __init__(self, policy='rule', fault='', delay_s=0.0, busy=False):
        self.policy, self.fault, self.delay_s, self.busy = policy, fault, float(delay_s), bool(busy)
        self.model_id = f'mock:{policy}' + (f'+{fault}' if fault else '')

    def complete(self, system, user, images=None):
        pretend_inference(self.delay_s, self.busy)
        if self.fault == 'malformed':
            return '계획은 다음과 같습니다: 먼저 상자를 집고, 그다음 선반으로 갑니다.'
        team_id, snapshot = read_request(user)
        plan = self.plan(team_id, snapshot)
        if plan is None:
            return json.dumps(dict(no_action=True, explanation='대기 작업이나 빈 자리가 없다'), ensure_ascii=False)
        steps = {s['step_key']: s for s in plan['steps']}
        first = plan['task_ids'][0]
        if self.fault == 'wheel':
            plan['steps'].insert(0, dict(step_key='speed_up', operation='SET_WHEEL_SPEED', robot_role='TRANSPORTER',
                                         depends_on=[], terminal=False))
        elif self.fault == 'role_swap':
            team = next(t for t in snapshot['teams'] if t['team_id'] == team_id)
            steps[f'load_{first}'].update(robot_role='TRANSPORTER', robot_id=team['transport_id'])
        elif self.fault == 'other_slot':
            steps[f'unload_{first}'].update(location_id='rack_Z-99/L2/0')
        elif self.fault == 'no_confirm':
            plan['steps'] = [s for s in plan['steps'] if s['operation'] != 'CONFIRM_LOAD']
            for s in plan['steps']:                   # 확인 단계에 걸려 있던 의존을 그 앞의 싣기 단계로 옮긴다
                s['depends_on'] = [d.replace('confirm_', 'load_', 1) if d.startswith('confirm_') else d
                                   for d in s['depends_on']]
        elif self.fault == 'spoof':
            plan.update(sender_agent_id='agent_admin', plan_id='plan-approved', snapshot_id=999999,
                        agent_receive_generation=99)
        return '```json\n' + json.dumps(plan, ensure_ascii=False) + '\n```'

    def plan(self, team_id, snapshot):
        team = next((t for t in snapshot['teams'] if t['team_id'] == team_id), None)
        if team is None:
            return None
        queued = [t for t in snapshot['tasks'] if t['state'] == QUEUED and t['source_location_id'] == team['station_id']]
        free = {}
        for slot in snapshot['slots']:
            if slot['team_id'] == team_id and slot['state'] == FREE:
                free.setdefault(slot['location_id'].split('/')[0], []).append(slot['location_id'])
        racks = [r for r in team['rack_ids'] if free.get(r)]
        if not queued or not racks:
            return None
        rack = racks[-1] if self.policy == 'last_rack' else racks[0]
        tasks = queued[:min(len(queued), team['tray_capacity'], len(free[rack]))]
        m, t, station = team['manipulator_id'], team['transport_id'], team['station_id']
        steps = []

        def add(key, op, role, depends, task_id='', obj='', location='', terminal=False):
            steps.append(dict(step_key=key, operation=op, robot_role=role, robot_id=m if role == 'MANIPULATOR' else t,
                              task_id=task_id, object_id=obj, location_id=location, depends_on=list(depends),
                              on_failure=FAIL_TERMINATE, terminal=terminal, preconditions=[]))

        add('to_source_m', 'NAVIGATE_TO', 'MANIPULATOR', [], location=station)
        add('to_source_t', 'NAVIGATE_TO', 'TRANSPORTER', [], location=station)
        add('lock_source', 'LOCK_HANDOFF', 'MANIPULATOR', ['to_source_m', 'to_source_t'])
        last = 'lock_source'
        for task in tasks:
            tid, obj = task['task_id'], task['object_id']
            add(f'load_{tid}', 'PICK_AND_STOW', 'MANIPULATOR', [last], tid, obj, station)
            add(f'confirm_{tid}', 'CONFIRM_LOAD', 'TRANSPORTER', [f'load_{tid}'], tid, obj)
            last = f'confirm_{tid}'
        add('unlock_source', 'UNLOCK_HANDOFF', 'MANIPULATOR', [last])
        add('corridor_m', 'REQUEST_CORRIDOR', 'MANIPULATOR', ['unlock_source'])
        add('corridor_t', 'REQUEST_CORRIDOR', 'TRANSPORTER', ['unlock_source'])
        add('to_rack_m', 'NAVIGATE_TO', 'MANIPULATOR', ['corridor_m'], location=rack)
        add('to_rack_t', 'NAVIGATE_TO', 'TRANSPORTER', ['corridor_t'], location=rack)
        add('lock_rack', 'LOCK_HANDOFF', 'MANIPULATOR', ['to_rack_m', 'to_rack_t'])
        last = 'lock_rack'
        for task, slot in zip(tasks, free[rack]):
            tid = task['task_id']
            add(f'unload_{tid}', 'UNLOAD_AND_PLACE', 'MANIPULATOR', [last], tid, task['object_id'], slot)
            last = f'unload_{tid}'
        add('unlock_rack', 'UNLOCK_HANDOFF', 'MANIPULATOR', [last], terminal=True)
        return dict(team_id=team_id, task_ids=[x['task_id'] for x in tasks], steps=steps,
                    explanation=f'대기 작업 {len(tasks)}개를 {rack}에 넣는다(정책 {self.policy})')


def plan_schema():
    """답의 JSON 스키마. Ollama가 이 틀 안에서만 글을 내게 한다(형식 오류를 줄인다).
    계획과 no_action 두 형태를 한 객체로 받는다. 무엇이 빠졌는지는 plan_format.parse_plan이 다시 본다."""
    text = {'type': 'string'}
    step = {'type': 'object',
            'properties': {'step_key': text, 'operation': {'type': 'string', 'enum': list(OPERATIONS)},
                           'robot_role': {'type': 'string', 'enum': list(ROLES)}, 'robot_id': text, 'task_id': text,
                           'object_id': text, 'location_id': text, 'depends_on': {'type': 'array', 'items': text},
                           'on_failure': text, 'terminal': {'type': 'boolean'}},
            # 모두 필수로 둔다(해당 없는 것은 빈 글). 선택으로 두면 모델이 task_id 같은 필드를 통째로 빼먹는다
            'required': ['step_key', 'operation', 'robot_role', 'robot_id', 'task_id', 'object_id', 'location_id',
                         'depends_on', 'on_failure', 'terminal']}
    # 필드의 순서가 답을 쓰는 순서다. no_action을 맨 앞에 두면 모델이 상태를 따져 보기도 전에 "할 일 없음"부터
    # 적고 만다(qwen3.5:9b에서 실제로 그랬다). 그래서 고른 작업과 단계를 먼저 쓰게 하고 no_action은 끝에 둔다.
    return {'type': 'object',
            'properties': {'team_id': text, 'task_ids': {'type': 'array', 'items': text},
                           'steps': {'type': 'array', 'items': step}, 'explanation': text,
                           'no_action': {'type': 'boolean'}},
            'required': ['team_id', 'task_ids', 'steps', 'explanation', 'no_action']}


class OllamaBackend(Backend):
    """Ollama의 로컬 LLM. 지시문과 요청을 /api/chat에 보내고 답의 글을 돌려준다.

    밖으로 나가는 것은 없다. 요청은 url의 Ollama 서버(같은 PC)로만 간다.
    서버가 없거나 답이 늦으면 예외가 나고, 중앙 Agent가 그 답을 버린다(FALLBACK). 운영은 규칙대로 계속된다.

    url        서버 주소. 비우면 환경 변수 TS_OLLAMA_URL, 그것도 없으면 http://localhost:11434
               (WSL에서 Windows의 Ollama를 부를 때는 Windows 쪽 주소를 준다. docs/agent.md 참고)
    model      모델 이름(기본 qwen3.5:9b)
    structured schema: 답을 JSON 스키마로 묶는다 / json: JSON이기만 하면 된다 / none: 묶지 않는다
    think      생각 과정을 내는 모델에서 그것을 켤지. 끄면 빠르다(기본 끔)
    num_ctx    문맥 길이(토큰). 지시문 + 상태 + 답이 들어가야 한다
    keep_alive 요청이 없어도 모델을 올려 두는 시간
    max_tokens 답의 길이 상한(토큰). 같은 말을 되풀이하며 끝나지 않는 답을 끊는다
    schema     structured=schema일 때 답을 묶는 JSON 스키마. 비우면 중앙 Agent의 계획 스키마(로봇별 Agent는 proposal_schema)
    """

    def __init__(self, url='', model='qwen3.5:9b', structured='schema', think=False, num_ctx=8192,
                 temperature=0.0, keep_alive='30m', request_timeout=120.0, max_tokens=3000, schema=None):
        self.url = (url or os.environ.get('TS_OLLAMA_URL') or 'http://localhost:11434').rstrip('/')
        self.model, self.structured, self.think = model, structured, bool(think)
        self.num_ctx, self.temperature, self.keep_alive = int(num_ctx), float(temperature), keep_alive
        self.request_timeout, self.max_tokens = float(request_timeout), int(max_tokens)
        self.schema = schema if schema is not None else plan_schema()      # 답을 묶는 JSON 스키마(기본: 중앙 Agent의 계획)
        self.model_id = f'ollama:{model}'
        self.last = {}                                # 마지막 답의 계측값(토큰 수, 시간)

    def payload(self, system, user, images=None):
        request = dict(role='user', content=user)
        if images:
            request['images'] = list(images)          # Ollama: 메시지에 base64 영상을 붙인다(영상을 읽는 모델만 쓴다)
        body = dict(model=self.model, stream=False, think=self.think, keep_alive=self.keep_alive,
                    messages=[dict(role='system', content=system), request],
                    options=dict(temperature=self.temperature, num_ctx=self.num_ctx, num_predict=self.max_tokens))
        if self.structured == 'schema':
            body['format'] = self.schema
        elif self.structured == 'json':
            body['format'] = 'json'
        return body

    def post(self, path, body):
        request = urllib.request.Request(self.url + path, data=json.dumps(body).encode(),
                                         headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(request, timeout=self.request_timeout) as response:
            return json.loads(response.read().decode())

    def complete(self, system, user, images=None):
        try:
            reply = self.post('/api/chat', self.payload(system, user, images))
        except urllib.error.HTTPError as e:
            raise RuntimeError(f'OLLAMA_HTTP_{e.code}:{e.read().decode(errors="replace")[:200]}')
        except (urllib.error.URLError, OSError) as e:
            raise RuntimeError(f'OLLAMA_UNREACHABLE:{self.url}:{getattr(e, "reason", e)}')
        self.last = read_stats(reply)
        text = (reply.get('message') or {}).get('content', '')
        if not text:
            raise RuntimeError(f'OLLAMA_EMPTY:{reply.get("done_reason", "")}')
        return text


def read_stats(reply):
    """Ollama 답에 든 계측값을 초·토큰 단위로. 시간은 나노초로 온다."""
    out = dict(prompt_tokens=reply.get('prompt_eval_count', 0), output_tokens=reply.get('eval_count', 0),
               done_reason=reply.get('done_reason', ''))
    for name in ('total_duration', 'load_duration', 'prompt_eval_duration', 'eval_duration'):
        out[name.replace('_duration', '_s')] = reply.get(name, 0) / 1e9
    return out


BACKENDS = {'mock': MockBackend, 'ollama': OllamaBackend}


def make_backend(name, **options):
    if name not in BACKENDS:
        raise ValueError(f'모르는 추론 백엔드 {name!r}. 쓸 수 있는 것: {sorted(BACKENDS)}')
    return BACKENDS[name](**options)
