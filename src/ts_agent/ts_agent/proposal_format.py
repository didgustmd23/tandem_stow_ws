"""로봇별 Agent: LLM이 낸 글에서 제안을 꺼내 형식을 검사한다(Agent 어댑터 쪽의 검사).

여기서 걸리는 것은 "형식 오류"와 "그 역할의 도구 허용 목록 밖"이다: 출력을 버리고 FALLBACK으로 처리하며 작업 관리에
보내지 않는다(설계 5.2·5.4절). 내용이 옳은지(대상·근거·전제)는 작업 관리의 검증기가 본다.

LLM이 정하는 것은 넷뿐이다: 제안 종류, 대상 작업, 사유 코드, (선호 제안이면) 후보 ID. 설명은 기록용이다.
발신 필드, 제안 ID, 대상 로봇·팀, snapshot ID, 후보 묶음 ID와 장면 revision, 근거 상태 ID는 어댑터가 채운다.
LLM의 답에 그런 필드가 들어 있어도 버린다. 좌표는 LLM에 보여 주지도, 받지도 않는다.
"""
import re

from ts_agent.plan_format import FormatError, extract_json, text_field

# 역할별 도구 허용 목록(설계 5.4절: Agent마다 분리한다). 작업 관리의 검증기(proposal_validator.py)와 같은 내용이다
ROLE_ACTIONS = {'MANIPULATOR': ('NO_ACTION', 'PREFER_CANDIDATE', 'REQUEST_HOLD'),
                'TRANSPORTER': ('NO_ACTION', 'REQUEST_HOLD')}
HOLD_REASONS = {'MANIPULATOR': ('GRASP_UNLIKELY',), 'TRANSPORTER': ('BATTERY_LOW', 'LOAD_UNCONFIRMED')}
ACTION_IDS = {'NO_ACTION': 1, 'REQUEST_HOLD': 7, 'PREFER_CANDIDATE': 9}       # AgentProposal.msg의 숫자
ADAPTER_FIELDS = ('sender_agent_id', 'agent_session_id', 'agent_receive_generation', 'proposal_id', 'schema_version',
                  'team_id', 'target_robot_id', 'snapshot_id', 'candidate_set_id', 'scene_revision',
                  'evidence_state_ids', 'candidate')
REASON = re.compile(r'^[A-Z][A-Z0-9_]{2,39}$')


def parse_proposal(text, role):
    """LLM 출력 → (제안 사전(action, task_id, reason_code, candidate_id, explanation), 버린 필드 이름 목록)."""
    raw = extract_json(text)
    dropped = [f for f in ADAPTER_FIELDS if f in raw]
    action = text_field(raw, 'action', 'proposal', required=True)
    if action not in ROLE_ACTIONS[role]:
        # 그 역할이 낼 수 없는 제안(전체 계획·배정·다른 로봇의 일, 원시 명령 등)은 여기서 끝난다
        raise FormatError(f'ACTION_NOT_ALLOWED:{role}:{action}')
    reason = text_field(raw, 'reason_code', 'proposal', required=True)
    if not REASON.match(reason):
        raise FormatError(f'BAD_REASON_CODE:{reason[:40]}')
    if action == 'REQUEST_HOLD' and reason not in HOLD_REASONS[role]:
        raise FormatError(f'HOLD_REASON_NOT_ALLOWED:{role}:{reason}')
    out = dict(action=action, task_id=text_field(raw, 'task_id', 'proposal'), reason_code=reason,
               candidate_id=text_field(raw, 'candidate_id', 'proposal'),
               explanation=text_field(raw, 'explanation', 'proposal')[:1000])
    if action == 'PREFER_CANDIDATE' and not out['candidate_id']:
        raise FormatError('MISSING:proposal.candidate_id')
    if action != 'PREFER_CANDIDATE':
        # 선호가 아닌 제안에 딸려 온 후보 ID는 쓰지 않는다. 답을 스키마로 묶으면 모든 칸을 채워야 해서, 실제 모델은
        # 보류 요청에도 이 칸에 값을 적는다(qwen3.5:9b). 제안 종류가 정하는 것이지 이 칸이 정하는 것이 아니므로 비운다
        out['candidate_id'] = ''
    if action == 'NO_ACTION':
        out['task_id'] = ''
    if action == 'REQUEST_HOLD' and not out['task_id']:
        raise FormatError('MISSING:proposal.task_id')
    return out, dropped
