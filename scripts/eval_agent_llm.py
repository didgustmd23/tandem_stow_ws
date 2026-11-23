#!/usr/bin/env python3
"""중앙 Agent의 추론 모델을 잰다: 같은 상황들을 모델에 주고, 답이 검사를 통과하는지와 걸린 시간을 본다.

ROS와 시뮬레이션 없이 돈다. 중앙 Agent가 쓰는 것과 같은 지시문·형식 검사·작업 관리의 검증기를 그대로 쓴다.

  python3 scripts/eval_agent_llm.py                         # Ollama의 qwen3.5:9b, 상황 24개
  python3 scripts/eval_agent_llm.py --model gemma3:12b       # 다른 모델
  python3 scripts/eval_agent_llm.py --parallel 3             # 세 Agent가 한 서버를 함께 쓸 때처럼 3개씩 동시에
  python3 scripts/eval_agent_llm.py --backend mock           # 모의 LLM(기준선: 전부 통과해야 한다)
  python3 scripts/eval_agent_llm.py --url http://주소:11434  # 서버 주소(없으면 TS_OLLAMA_URL, localhost 순)

재는 것
  형식 통과     답이 계획 형식에 맞는가(plan_format.parse_plan)
  검증 통과     작업 관리의 검증기를 통과하는가(plan_validator.validate). 첫 답 / 거절 사유를 붙여 2번까지 다시 물은 뒤
  규칙과 같음   고른 자리가 규칙 계획과 같은가(달라도 틀린 것은 아니다)
  시간          요청 한 번의 벽시계 시간. 중앙 Agent의 시간 제한(기본 20초)을 넘으면 그 답은 버려진다
"""
import argparse
import copy
import json
import os
import random
import statistics
import sys
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
for package in ('ts_agent', 'ts_operations'):
    sys.path.insert(0, os.path.join(HERE, '..', 'src', package))

from ts_agent.backend import make_backend                      # noqa: E402
from ts_agent.plan_format import FormatError, parse_plan       # noqa: E402
from ts_agent.prompts import SYSTEM, user_prompt               # noqa: E402
from ts_operations import plan_validator                       # noqa: E402

QUEUED, RUNNING, FREE, OCCUPIED = 1, 3, 1, 3
MAX_RETRIES = 2


def base_snapshot(tasks, capacity=3, racks=('rack_A-03', 'rack_A-04'), slots_per_rack=3):
    return dict(
        snapshot_id=7, schema_version=1, mode=1, missing_sources=[], corridors=[],
        teams=[dict(team_id='team_1', manipulator_id='robot_1', transport_id='robot_2', station_id='IB-01',
                    tray_capacity=capacity, rack_ids=list(racks), stopped=False)],
        robots=[dict(robot_id='robot_1', team_id='team_1', role='MANIPULATOR', availability='AVAILABLE', fault_reason=''),
                dict(robot_id='robot_2', team_id='team_1', role='TRANSPORTER', availability='AVAILABLE', fault_reason='')],
        tasks=[dict(task_id=f'task-{i + 1:04d}', object_id=f'box_{i + 1:03d}', state=QUEUED,
                    source_location_id='IB-01', destination_location_id='', team_id='') for i in range(tasks)],
        slots=[dict(location_id=f'{rack}/L2/{i}', team_id='team_1', state=FREE, object_id='', task_id='')
               for rack in racks for i in range(slots_per_rack)])


def scenarios(count, seed):
    """상황 목록 [(이름, snapshot)]. 앞의 것들은 정해진 경우, 나머지는 무작위로 섞은 경우."""
    out = [('작업 1개', base_snapshot(1)), ('작업 2개', base_snapshot(2)), ('작업 3개', base_snapshot(3))]
    s = base_snapshot(4)
    out.append(('작업 4개, 적재함 3칸', s))
    s = base_snapshot(2)
    s['slots'][0].update(state=OCCUPIED, object_id='box_901')
    out.append(('첫 자리가 차 있음', s))
    s = base_snapshot(2)
    for slot in s['slots'][:3]:
        slot.update(state=OCCUPIED, object_id='box_9xx')
    out.append(('첫 선반이 가득 참', s))
    s = base_snapshot(3)
    s['tasks'][0].update(state=RUNNING)
    out.append(('작업 하나는 이미 진행 중', s))
    s = base_snapshot(3)
    for slot in s['slots'][1:]:
        slot.update(state=OCCUPIED, object_id='box_9xx')
    out.append(('빈 자리가 하나뿐', s))
    out.append(('대기 작업 없음', base_snapshot(0)))
    s = base_snapshot(2)
    for slot in s['slots']:
        slot.update(state=OCCUPIED, object_id='box_9xx')
    out.append(('빈 자리 없음', s))
    s = base_snapshot(2, capacity=1)
    out.append(('적재함 1칸', s))
    s = base_snapshot(2)
    s['tasks'].append(dict(task_id='task-0099', object_id='box_099', state=QUEUED, source_location_id='IB-02',
                           destination_location_id='', team_id=''))
    s['slots'].append(dict(location_id='rack_B-01/L2/0', team_id='team_2', state=FREE, object_id='', task_id=''))
    out.append(('다른 팀의 작업과 자리가 섞임', s))
    rng = random.Random(seed)
    while len(out) < count:
        s = base_snapshot(rng.randint(1, 4), capacity=rng.choice([2, 3, 3]))
        for slot in s['slots']:
            if rng.random() < 0.35:
                slot.update(state=OCCUPIED, object_id='box_9xx')
        for task in s['tasks']:
            if rng.random() < 0.15:
                task.update(state=RUNNING)
        out.append((f'무작위 {len(out) + 1}', s))
    return out[:count]


WINDOWS_CURL = '/mnt/c/Windows/System32/curl.exe'


def post_through_windows(backend):
    """WSL에서 Windows의 Ollama에 직접 닿지 못할 때(Windows 방화벽) 쓰는 길: Windows의 curl.exe로 요청을 보낸다.
    측정용이다. 중앙 Agent(ROS 노드)는 이 길을 쓰지 않는다. 요청마다 프로세스를 띄우므로 0.1초쯤 더 걸린다."""
    import subprocess

    def post(path, body):
        done = subprocess.run([WINDOWS_CURL, '-sS', '-m', str(int(backend.request_timeout)), '-H',
                               'Content-Type: application/json', '--data-binary', '@-', backend.url + path],
                              input=json.dumps(body).encode(), capture_output=True)
        if done.returncode != 0:
            raise OSError(f'curl.exe {done.returncode}: {done.stderr.decode(errors="replace")[:160]}')
        reply = json.loads(done.stdout.decode())
        if 'error' in reply:
            raise RuntimeError(f'OLLAMA_ERROR:{str(reply["error"])[:200]}')
        return reply
    backend.post = post
    return backend


def submitted(plan, snapshot):
    plan = copy.deepcopy(plan)
    plan.update(sender_agent_id='agent_central', agent_session_id='eval', agent_receive_generation=1, plan_id='plan-eval',
                plan_revision=1, snapshot_id=snapshot['snapshot_id'], schema_version=1)
    return plan


def run_one(make, name, snapshot, timeout):
    """상황 하나: 중앙 Agent처럼 묻고, 거절되면 사유를 붙여 2번까지 다시 묻는다."""
    backend = make()
    rule = plan_validator.rule_plan(snapshot, 'team_1')
    expect_plan = rule is not None
    row = dict(name=name, expect_plan=expect_plan, attempts=[], final='')
    feedback = ''
    for _ in range(1 + MAX_RETRIES):
        t0 = time.monotonic()
        attempt = dict(result='', detail='')
        try:
            text = backend.complete(SYSTEM, user_prompt(snapshot, 'team_1', feedback))
            attempt.update(getattr(backend, 'last', {}))
            plan, _ = parse_plan(text)
            if plan is None:
                attempt['result'] = 'NO_ACTION'
            else:
                ok, code, detail = plan_validator.validate(submitted(plan, snapshot), snapshot)
                attempt.update(result='OK' if ok else code, detail=detail)
                if ok:
                    attempt['same_as_rule'] = bool(rule) and (plan_validator.destinations_of(plan)
                                                              == plan_validator.destinations_of(rule))
                    attempt['steps'] = len(plan['steps'])
        except FormatError as e:
            attempt.update(result='FORMAT', detail=str(e))
        except Exception as e:                        # 서버 없음, 시간 초과 등
            attempt.update(result='BACKEND', detail=str(e)[:160])
        attempt['seconds'] = time.monotonic() - t0
        attempt['over_limit'] = attempt['seconds'] > timeout
        row['attempts'].append(attempt)
        # 중앙 Agent는 형식 오류·백엔드 오류·no_action에는 다시 묻지 않는다. 작업 관리가 거절한 계획만 다시 묻는다
        if attempt['result'] in ('OK', 'NO_ACTION', 'FORMAT', 'BACKEND'):
            break
        feedback = f'{attempt["result"]} {attempt["detail"]}'.strip()
    first, last = row['attempts'][0], row['attempts'][-1]
    good = 'OK' if expect_plan else 'NO_ACTION'
    row.update(first_ok=first['result'] == good, final_ok=last['result'] == good, final=last['result'])
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--backend', default='ollama', choices=['ollama', 'mock'])
    p.add_argument('--model', default='qwen3.5:9b')
    p.add_argument('--url', default='')
    p.add_argument('--structured', default='schema', choices=['schema', 'json', 'none'])
    p.add_argument('--think', action='store_true')
    p.add_argument('--num-ctx', type=int, default=8192)
    p.add_argument('--count', type=int, default=24)
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--parallel', type=int, default=1, help='동시에 보내는 요청 수')
    p.add_argument('--timeout', type=float, default=20.0, help='중앙 Agent의 시간 제한(초). 넘긴 답을 센다')
    p.add_argument('--windows-curl', action='store_true',
                   help='WSL에서 Windows의 curl.exe를 거쳐 보낸다(방화벽 때문에 직접 닿지 않을 때)')
    p.add_argument('--out', default='', help='결과를 JSON으로 남길 파일')
    a = p.parse_args()

    def make():
        if a.backend == 'mock':
            return make_backend('mock')
        backend = make_backend('ollama', url=a.url, model=a.model, structured=a.structured, think=a.think,
                               num_ctx=a.num_ctx)
        return post_through_windows(backend) if a.windows_curl else backend

    label = make().model_id
    cases = scenarios(a.count, a.seed)
    if a.backend == 'ollama':                         # 모델을 올리는 시간을 재는 값에서 뺀다
        t0 = time.monotonic()
        try:
            make().post('/api/chat', dict(model=a.model, stream=False, think=False, keep_alive='30m',
                                          messages=[dict(role='user', content='ok')], options=dict(num_ctx=a.num_ctx)))
        except Exception as e:
            sys.exit(f'Ollama 서버에 닿지 않는다({make().url}): {e}')
        print(f'모델 올리기 {time.monotonic() - t0:.1f}초')
    print(f'{label}, 상황 {len(cases)}개, 동시 {a.parallel}, 형식 묶기 {a.structured}')
    t0 = time.monotonic()
    with ThreadPoolExecutor(a.parallel) as pool:
        rows = list(pool.map(lambda c: run_one(make, c[0], c[1], a.timeout), cases))
    wall = time.monotonic() - t0
    for r in rows:
        tries = ' → '.join(f'{x["result"]}({x["seconds"]:.1f}초)' for x in r['attempts'])
        detail = r['attempts'][-1]['detail'] if not r['final_ok'] else ''
        print(f'  {"통과" if r["final_ok"] else "실패"}  {r["name"]:<26} {tries} {detail}')
    attempts = [x for r in rows for x in r['attempts']]
    seconds = sorted(x['seconds'] for x in attempts)
    plans = [r for r in rows if r['expect_plan']]
    accepted = [r['attempts'][-1] for r in plans if r['final'] == 'OK']
    tokens = [x['output_tokens'] / x['eval_s'] for x in attempts if x.get('eval_s')]
    summary = dict(
        model=label, cases=len(rows), parallel=a.parallel, structured=a.structured,
        first_ok=sum(r['first_ok'] for r in rows), final_ok=sum(r['final_ok'] for r in rows),
        format_errors=sum(x['result'] == 'FORMAT' for x in attempts),
        backend_errors=sum(x['result'] == 'BACKEND' for x in attempts),
        same_as_rule=sum(bool(x.get('same_as_rule')) for x in accepted), accepted=len(accepted),
        seconds_median=statistics.median(seconds), seconds_p90=seconds[int(0.9 * (len(seconds) - 1))],
        seconds_max=seconds[-1], over_limit=sum(x['over_limit'] for x in attempts), requests=len(attempts),
        tokens_per_s=statistics.median(tokens) if tokens else 0.0, wall_s=wall)
    print(f'첫 답 통과 {summary["first_ok"]}/{len(rows)}, 다시 물은 뒤 통과 {summary["final_ok"]}/{len(rows)}, '
          f'형식 오류 {summary["format_errors"]}, 백엔드 오류 {summary["backend_errors"]}')
    print(f'받아들여진 계획 {len(accepted)}건 중 규칙과 같은 자리 {summary["same_as_rule"]}건')
    print(f'요청 {len(attempts)}건의 시간: 중앙값 {summary["seconds_median"]:.1f}초, 90% {summary["seconds_p90"]:.1f}초, '
          f'최대 {summary["seconds_max"]:.1f}초, 제한({a.timeout:.0f}초) 초과 {summary["over_limit"]}건, '
          f'출력 {summary["tokens_per_s"]:.0f} 토큰/초, 전체 {wall:.0f}초')
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            json.dump(dict(summary=summary, rows=rows), f, ensure_ascii=False, indent=1)
    return 0 if summary['final_ok'] == len(rows) else 1


if __name__ == '__main__':
    sys.exit(main())
