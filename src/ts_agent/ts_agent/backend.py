"""추론 백엔드: 지시문과 상태 글을 받아 LLM의 답(글)을 돌려준다.

중앙 Agent는 Backend 하나만 안다. 어떤 모델을 쓰는지는 여기서 갈아 끼운다(설계 5.4절: 모델·프롬프트·도구 스키마를
교체 가능하게 둔다). 새 백엔드는 Backend를 상속해 complete()를 채우고 BACKENDS에 이름을 올리면 된다.

지금 있는 것은 모의 LLM(mock) 하나다. 실제 모델은 아직 정하지 않았다(외부 API와 로컬 추론 서버 중 미정).
외부 API를 붙일 때는 무엇을 밖으로 보내는지(상태의 어느 필드)부터 정해야 한다.
"""
import json
import time

from ts_agent.plan_format import FAIL_TERMINATE
from ts_agent.prompts import read_request

QUEUED, FREE = 1, 1


class Backend:
    model_id = 'none'

    def complete(self, system, user):
        """지시문(system)과 요청(user)을 받아 답의 글을 돌려준다. 실패하면 예외를 던진다."""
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
    """

    def __init__(self, policy='rule', fault='', delay_s=0.0):
        self.policy, self.fault, self.delay_s = policy, fault, float(delay_s)
        self.model_id = f'mock:{policy}' + (f'+{fault}' if fault else '')

    def complete(self, system, user):
        if self.delay_s > 0:
            time.sleep(self.delay_s)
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


BACKENDS = {'mock': MockBackend}


def make_backend(name, **options):
    if name not in BACKENDS:
        raise ValueError(f'모르는 추론 백엔드 {name!r}. 쓸 수 있는 것: {sorted(BACKENDS)}')
    return BACKENDS[name](**options)
