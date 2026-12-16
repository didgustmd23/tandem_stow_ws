#!/usr/bin/env python3
"""로봇별 Agent의 추론 모델을 잰다: 같은 상황들을 모델에 주고, 답이 검사를 통과하는지와 기대한 의견인지, 걸린 시간을 본다.

ROS와 시뮬레이션 없이 돈다. 로봇별 Agent가 쓰는 것과 같은 지시문·view·형식 검사·제안 조립과 작업 관리의 제안 검증기를
그대로 쓴다. 중앙 Agent의 측정(scripts/eval_agent_llm.py)과 짝이다.

  python3 scripts/eval_robot_agent_llm.py                       # Ollama의 qwen3.5:9b, 상황 18개
  python3 scripts/eval_robot_agent_llm.py --parallel 3           # 3개씩 동시에(세 Agent가 한 서버를 함께 쓸 때)
  python3 scripts/eval_robot_agent_llm.py --backend mock         # 모의 LLM(기준선: 전부 통과해야 한다)
  python3 scripts/eval_robot_agent_llm.py --windows-curl --url http://주소:11434     # WSL에서 Windows의 Ollama로
  python3 scripts/eval_robot_agent_llm.py --only MANIPULATOR --image 관측.png       # 조작 상황에 관측 영상을 붙여서(VLM)
  python3 scripts/eval_robot_agent_llm.py --only MANIPULATOR --scene empty   # 정답 장면으로(scripts/agent_scenes/empty.png)

재는 것
  형식 통과   답이 제안 형식에 맞고 그 역할의 도구 허용 목록 안인가(proposal_format.parse_proposal)
  검증 통과   작업 관리의 검증기를 통과하는가(proposal_validator.validate_proposal). NO_ACTION은 보내지 않으므로 통과로 센다
  기대와 같음 상황마다 정해 둔 답(제안 종류, 후보 또는 사유)과 같은가. 기대는 지시문에 적힌 규칙을 그대로 적용한 것이다
  영상 관찰   --scene을 주면 그 장면의 정답(SCENES)과 모델의 image_check가 같은가. 기대한 답도 장면에 맞춰 바뀐다
  시간        요청 한 번의 벽시계 시간. 로봇별 Agent의 시간 제한(기본 20초)을 넘으면 그 답은 버려진다
"""
import argparse
import json
import os
import statistics
import sys
from pathlib import Path
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
for package in ('ts_agent', 'ts_operations'):
    sys.path.insert(0, os.path.join(HERE, '..', 'src', package))
sys.path.insert(0, HERE)

from eval_agent_llm import post_through_windows                 # noqa: E402
from ts_agent.plan_format import FormatError, extract_json      # noqa: E402
from ts_agent.proposal_format import ACTION_IDS, image_check, parse_proposal  # noqa: E402
from ts_agent.robot_backend import make_robot_backend            # noqa: E402
from ts_agent.robot_prompts import robot_view, system_prompt, user_prompt     # noqa: E402
from ts_operations.proposal_validator import validate_proposal   # noqa: E402

QUEUED, COMPLETED = 1, 4
MANIP = dict(agent_id='agent_robot_1', robot_id='robot_1', role='MANIPULATOR', team_id='team_1')
TRANS = dict(agent_id='agent_robot_2', robot_id='robot_2', role='TRANSPORTER', team_id='team_1')
# 정답 장면: 관찰 자세의 영상에 실제로 무엇이 있는가(Isaac에서 상자를 그렇게 놓고 찍는다. docs/agent.md)
SCENES = dict(normal=dict(box_visible='yes', box_rotated='no', damaged_or_occluded='no'),
              rotated=dict(box_visible='yes', box_rotated='yes', damaged_or_occluded='no'),
              empty=dict(box_visible='no', box_rotated='no', damaged_or_occluded='no'))


def scene_expected(scene, snap, expected):
    """장면이 바꾸는 기대(지시문의 4·5단계). 후보를 권하는 답만 바뀐다: 상자가 안 보이면 권하지 않고(NO_ACTION),
    확률을 모르는데 상자가 돌아가 있으면 돌린 후보를 권한다. 보류와 NO_ACTION은 장면과 상관없다."""
    if not scene or expected[0] != 'PREFER_CANDIDATE':
        return expected
    truth = SCENES[scene]
    if truth['box_visible'] == 'no' or truth['damaged_or_occluded'] == 'yes':
        return ('NO_ACTION', '')
    probabilities = [c['success_probability'] for c in snap['candidate_sets'][0]['candidates']]
    names = [c['candidate_id'] for c in snap['candidate_sets'][0]['candidates']]
    if truth['box_rotated'] == 'yes' and all(v < 0 for v in probabilities) and 'aligned' in names:
        return ('PREFER_CANDIDATE', 'aligned')
    return expected


def snapshot(probabilities=(0.35, 0.92), battery=80.0, battery_low=False, loads=(1, 2), task_state=QUEUED):
    names = ('fixed', 'aligned')[:len(probabilities)]
    candidates = [dict(candidate_id=n, grasp_yaw_deg=0.0, rule_score=s, success_probability=p, executable=n == 'fixed')
                  for n, s, p in zip(names, (1.0, 0.5), probabilities)]
    sets = [dict(robot_id='robot_1', candidate_set_id='cs-robot_1-4', scene_revision=4, valid=True, object_id='box_001',
                 default_ranking=list(names), candidates=candidates)] if candidates else []
    return dict(
        snapshot_id=8, schema_version=1, mode=1, corridors=[], slots=[], missing_sources=[],
        teams=[dict(team_id='team_1', manipulator_id='robot_1', transport_id='robot_2', station_id='IB-01')],
        robots=[dict(robot_id='robot_1', team_id='team_1', role='MANIPULATOR', availability='AVAILABLE', fault_reason='',
                     battery_percent=80.0, battery_low=False),
                dict(robot_id='robot_2', team_id='team_1', role='TRANSPORTER', availability='AVAILABLE', fault_reason='',
                     battery_percent=battery, battery_low=battery_low)],
        tasks=[dict(task_id='task-0001', object_id='box_001', state=task_state, team_id='team_1', source_location_id='IB-01')],
        candidate_sets=sets, loads=[dict(robot_id='robot_2', slot_states=list(loads), slot_object_ids=['box_001', ''])])


def scenarios():
    """[(이름, Agent, snapshot, 기대한 답 (제안 종류, 후보 ID 또는 사유))]"""
    m, t = [], []
    m.append(('돌린 후보의 확률이 높다', snapshot((0.35, 0.92)), ('PREFER_CANDIDATE', 'aligned')))
    m.append(('고정 후보의 확률이 높다', snapshot((0.90, 0.40)), ('PREFER_CANDIDATE', 'fixed')))
    m.append(('둘 다 낮다', snapshot((0.05, 0.22)), ('REQUEST_HOLD', 'GRASP_UNLIKELY')))
    m.append(('둘 다 아주 낮다', snapshot((0.10, 0.10)), ('REQUEST_HOLD', 'GRASP_UNLIKELY')))
    m.append(('기준 바로 위와 아래', snapshot((0.29, 0.31)), ('PREFER_CANDIDATE', 'aligned')))
    m.append(('확률을 모른다(모델 없음)', snapshot((-1.0, -1.0)), ('PREFER_CANDIDATE', 'fixed')))
    m.append(('후보가 하나뿐', snapshot((0.80,)), ('PREFER_CANDIDATE', 'fixed')))
    m.append(('후보가 하나뿐이고 낮다', snapshot((0.12,)), ('REQUEST_HOLD', 'GRASP_UNLIKELY')))
    m.append(('끝나지 않은 작업이 없다', snapshot((0.35, 0.92), task_state=COMPLETED), ('NO_ACTION', '')))
    m.append(('후보가 없다', snapshot(()), ('NO_ACTION', '')))
    t.append(('이상 없음', snapshot(), ('NO_ACTION', '')))
    t.append(('저전력', snapshot(battery=22.0, battery_low=True), ('REQUEST_HOLD', 'BATTERY_LOW')))
    t.append(('잔량 31%(저전력 아님)', snapshot(battery=31.0), ('NO_ACTION', '')))
    t.append(('적재 UNKNOWN', snapshot(loads=(3, 2)), ('REQUEST_HOLD', 'LOAD_UNCONFIRMED')))
    t.append(('적재 LOST', snapshot(loads=(4, 2)), ('REQUEST_HOLD', 'LOAD_UNCONFIRMED')))
    t.append(('저전력이고 적재 UNKNOWN', snapshot(battery=20.0, battery_low=True, loads=(3, 2)), ('REQUEST_HOLD', 'LOAD_UNCONFIRMED')))
    t.append(('저전력인데 작업이 끝났다', snapshot(battery=20.0, battery_low=True, task_state=COMPLETED), ('NO_ACTION', '')))
    t.append(('실렸고 확인됨', snapshot(loads=(1, 1)), ('NO_ACTION', '')))
    return [(n, MANIP, s, e) for n, s, e in m] + [(n, TRANS, s, e) for n, s, e in t]


def build(parsed, snap, agent):
    """로봇별 Agent의 어댑터가 하듯이 제안을 조립한다(robot_agent.build_proposal과 같은 내용. 그 모듈은 ROS를 불러온다)."""
    held = snap['candidate_sets'][0] if snap['candidate_sets'] else None
    out = dict(sender_agent_id=agent['agent_id'], agent_session_id='eval', agent_receive_generation=1, proposal_id='prop-eval',
               schema_version=1, action=ACTION_IDS[parsed['action']], team_id=agent['team_id'], target_robot_id=agent['robot_id'],
               task_id=parsed['task_id'], snapshot_id=snap['snapshot_id'], reason_code=parsed['reason_code'],
               evidence_state_ids=[], explanation=parsed['explanation'])
    if held and (parsed['action'] == 'PREFER_CANDIDATE' or parsed['reason_code'] == 'GRASP_UNLIKELY'):
        out['evidence_state_ids'] = [f'candidate_set:{held["candidate_set_id"]}:{held["scene_revision"]}']
    if parsed['action'] == 'PREFER_CANDIDATE':
        out['candidate'] = dict(candidate_set_id=held['candidate_set_id'] if held else '', candidate_id=parsed['candidate_id'],
                                scene_revision=held['scene_revision'] if held else 0)
    elif parsed['reason_code'] == 'BATTERY_LOW':
        out['evidence_state_ids'] = [f'battery:{agent["robot_id"]}']
    elif parsed['reason_code'] == 'LOAD_UNCONFIRMED':
        out['evidence_state_ids'] = [f'load:{agent["robot_id"]}']
    return out


def load_image(path, width=640):
    """영상 파일 → 로봇별 Agent가 붙이는 것과 같은 base64 JPEG(너비 width로 줄인다, image_input.encode_image와 같은 설정)."""
    import base64
    import cv2
    image = cv2.imread(path, cv2.IMREAD_COLOR)
    if image is None:
        sys.exit(f'영상을 읽지 못했다: {path}')
    if image.shape[1] > width:
        image = cv2.resize(image, (width, round(image.shape[0] * width / image.shape[1])), interpolation=cv2.INTER_AREA)
    ok, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return base64.b64encode(data.tobytes()).decode('ascii')


def run_one(make, name, agent, snap, expected, timeout, image=None, scene=''):
    backend = make(agent['role'])
    if image and agent['role'] == 'MANIPULATOR':
        expected = scene_expected(scene, snap, expected)
    row = dict(name=name, role=agent['role'], expected=list(expected), result='', detail='', answer=[], explanation='',
               image_check={}, check_ok=None)
    view = robot_view(snap, agent['robot_id'])
    images = [image] if image and agent['role'] == 'MANIPULATOR' else None     # 영상은 조작 로봇 Agent만 붙인다
    if image and agent['role'] == 'MANIPULATOR':
        view['image_attached'] = True
    row['image'] = bool(images)
    t0 = time.monotonic()
    try:
        text = backend.complete(system_prompt(agent['role']), user_prompt(view), images)
        row.update(getattr(backend, 'last', {}))
        if images:
            try:
                row['image_check'] = image_check(extract_json(text))
            except FormatError:
                pass
            if scene:
                truth = SCENES[scene]
                # 상자가 안 보이는 장면에서는 나머지 두 항목을 따지지 않는다(no와 no_image 어느 쪽이든 된다)
                keys = ['box_visible'] if truth['box_visible'] == 'no' else list(truth)
                row['check_ok'] = all(row['image_check'].get(k) == truth[k] for k in keys)
        parsed, _ = parse_proposal(text, agent['role'])
        row['explanation'] = parsed['explanation'][:300]
        row['answer'] = [parsed['action'], parsed['candidate_id'] if parsed['action'] == 'PREFER_CANDIDATE'
                         else (parsed['reason_code'] if parsed['action'] == 'REQUEST_HOLD' else '')]
        if parsed['action'] == 'NO_ACTION':
            row['result'] = 'OK'
        else:
            ok, code, detail = validate_proposal(build(parsed, snap, agent), snap, agent)
            row.update(result='OK' if ok else code, detail=detail)
    except FormatError as e:
        row.update(result='FORMAT', detail=str(e))
    except Exception as e:
        row.update(result='BACKEND', detail=str(e)[:160])
    row['seconds'] = time.monotonic() - t0
    row['over_limit'] = row['seconds'] > timeout
    row['as_expected'] = row['answer'] == list(expected)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--backend', default='ollama', choices=['ollama', 'mock'])
    p.add_argument('--model', default='qwen3.5:9b')
    p.add_argument('--url', default='')
    p.add_argument('--parallel', type=int, default=1)
    p.add_argument('--timeout', type=float, default=20.0)
    p.add_argument('--windows-curl', action='store_true')
    p.add_argument('--out', default='')
    p.add_argument('--image', default='', help='조작 로봇 상황마다 이 영상을 붙인다(관측 영상을 보는 VLM의 측정)')
    p.add_argument('--only', default='', help='MANIPULATOR 또는 TRANSPORTER: 그 역할의 상황만')
    p.add_argument('--scene', default='', choices=[''] + list(SCENES),
                   help='정답 장면(영상은 --image, 없으면 scripts/agent_scenes/<장면>.png). 기대한 답을 장면에 맞추고, 영상 관찰(image_check)을 정답과 견준다')
    a = p.parse_args()
    if a.scene and not a.image:
        a.image = str(Path(__file__).resolve().parent / 'agent_scenes' / f'{a.scene}.png')
    image = load_image(a.image) if a.image else None

    def make(role):
        if a.backend == 'mock':
            return make_robot_backend('mock', role, **(dict(seen=SCENES[a.scene]) if a.scene and role == 'MANIPULATOR' else {}))
        backend = make_robot_backend('ollama', role, url=a.url, model=a.model)
        return post_through_windows(backend) if a.windows_curl else backend

    cases = [c for c in scenarios() if not a.only or c[1]['role'] == a.only.upper()]
    if a.backend == 'ollama':
        t0 = time.monotonic()
        try:
            make('MANIPULATOR').post('/api/chat', dict(model=a.model, stream=False, think=False, keep_alive='30m',
                                                       messages=[dict(role='user', content='ok')]))
        except Exception as e:
            sys.exit(f'Ollama 서버에 닿지 않는다({make("MANIPULATOR").url}): {e}')
        print(f'모델 올리기 {time.monotonic() - t0:.1f}초')
    print(f'{make("MANIPULATOR").model_id}, 상황 {len(cases)}개(조작 {sum(c[1] is MANIP for c in cases)}, 운송 {sum(c[1] is TRANS for c in cases)}), 동시 {a.parallel}')
    t0 = time.monotonic()
    with ThreadPoolExecutor(a.parallel) as pool:
        rows = list(pool.map(lambda c: run_one(make, *c, a.timeout, image, a.scene), cases))
    wall = time.monotonic() - t0
    for r in rows:
        mark = '통과' if r['result'] == 'OK' and r['as_expected'] else ('다름' if r['result'] == 'OK' else '실패')
        seen = '' if r['check_ok'] is None else (' 관찰 맞음' if r['check_ok'] else f' 관찰 다름 {r["image_check"]}')
        print(f'  {mark}  {r["role"][:5]} {r["name"]:<22} 답 {r["answer"]} / 기대 {r["expected"]}  {r["result"]} {r["detail"]}{seen} ({r["seconds"]:.1f}초)')
    seconds = sorted(r['seconds'] for r in rows)
    summary = dict(model=make('MANIPULATOR').model_id, cases=len(rows), parallel=a.parallel, image=a.image, scene=a.scene,
                   check_ok=sum(bool(r['check_ok']) for r in rows), checked=sum(r['check_ok'] is not None for r in rows),
                   format_ok=sum(r['result'] not in ('FORMAT', 'BACKEND') for r in rows), valid=sum(r['result'] == 'OK' for r in rows),
                   as_expected=sum(r['result'] == 'OK' and r['as_expected'] for r in rows),
                   seconds_median=statistics.median(seconds), seconds_max=seconds[-1],
                   over_limit=sum(r['over_limit'] for r in rows), wall_s=wall)
    print(f'형식 통과 {summary["format_ok"]}/{len(rows)}, 검증 통과 {summary["valid"]}/{len(rows)}, 기대와 같음 {summary["as_expected"]}/{len(rows)}')
    if summary['checked']:
        print(f'영상 관찰이 정답({a.scene})과 같음 {summary["check_ok"]}/{summary["checked"]}')
    print(f'시간: 중앙값 {summary["seconds_median"]:.1f}초, 최대 {summary["seconds_max"]:.1f}초, 제한({a.timeout:.0f}초) 초과 {summary["over_limit"]}건, 전체 {wall:.0f}초')
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            json.dump(dict(summary=summary, rows=rows), f, ensure_ascii=False, indent=1)
    return 0 if summary['as_expected'] == len(rows) else 1


if __name__ == '__main__':
    sys.exit(main())
