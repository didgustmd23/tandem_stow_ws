# E 계층: LLM Agent

설계 문서(`DETAILED_DESIGN.md`) 5절의 중앙·로봇별 LLM Agent를 구현해 가는 기록이다. 2026-11-23에 첫 단계를 넣었다.

- [지금 있는 것](#지금-있는-것)
- [실행](#실행)
- [구조](#구조)
- [작업 관리의 검증](#작업-관리의-검증)
- [검증 결과](#검증-결과)
- [설계와 다른 점, 아직 없는 것](#설계와-다른-점-아직-없는-것)

## 지금 있는 것

**ADVISORY 모드의 중앙 Agent.** 중앙 Agent가 현재 상태를 읽고 한 팀의 다음 회차 계획을 만들어 내면, 작업 관리가 검증하고 기록한다. 계획은 실행에 쓰이지 않는다. 실제 작업과 목적지는 지금까지처럼 작업 관리의 규칙이 정한다.

| 설계 5.1절의 모드 | 상태 |
|---|---|
| OFF | 기본값. Agent 창구가 뜨지 않고 snapshot도 내지 않는다 |
| ADVISORY | 구현함. 계획을 받아 검증·기록하고, 규칙 계획·실제 배정과 견준다 |
| ASSISTED | 지원하지 않는다. 요청하면 ADVISORY로 뜬다 |

ASSISTED를 막아 둔 이유: 설계는 실제 발신자 인증(SROS2)이 검증되기 전의 ASSISTED를 금지한다. 지금은 인증이 없다.

**추론은 모의 LLM이 한다.** 실제 모델은 연결하지 않았다. 설계에서도 외부 API와 로컬 추론 서버 중 미정이다. 백엔드는 갈아 끼울 수 있게 만들었고(`src/ts_agent/ts_agent/backend.py`), 모의 LLM으로 계획 형식·검증·거절·격리의 흐름을 끝까지 확인했다. 모의 LLM은 추론 품질을 흉내 내지 않는다. 정해진 정책으로 계획을 만들고, 시험을 위해 일부러 잘못된 답을 낼 수 있다.

## 실행

```bash
scripts/demo_agent.sh              # 시뮬레이션 없이 12가지 경우 확인 (약 3분)
scripts/demo_agent.sh rule forged  # 이름을 준 경우만
scripts/demo_agent.sh --sim 2      # 전체 운송 시나리오를 ADVISORY로 (화면 없음, 약 10분)
```

`--sim`에서 `TS_AGENT_POLICY=last_rack`을 주면 모의 LLM이 규칙과 다른 선반을 고른다. 계획이 실행에 쓰이지 않는다는 것을 눈으로 볼 수 있다.

기존 시연에 붙이려면 환경 변수를 준다.

```bash
TS_AGENT_MODE=ADVISORY scripts/demo_ops.sh --headless 2
```

단위 시험:

```bash
source install/setup.bash
python3 -m pytest src/ts_operations/test src/ts_agent/test -q
```

기록은 작업 기록 파일(`log/ops_ledger.jsonl`)에 함께 남는다.

| kind | 내용 |
|---|---|
| `agent_mode` | Agent 창구가 뜬 모드 |
| `agent_plan` | 받은 계획 하나: 발신, 근거 snapshot, 작업, 고른 목적지, 결정, 사유, 규칙 계획과 같은지 |
| `agent_advice_outcome` | 작업 하나: Agent가 권한 자리와 규칙이 실제로 정한 자리 |
| `agent_quarantined` | Agent 격리 |
| `agent_session` | Agent의 세션이 바뀜(다시 떴음) |

## 구조

```
작업 관리 (ts_operations)                         중앙 Agent (ts_agent)
  agent_desk.py                                     central_agent.py
    상태 묶기 ──── /fleet/agent/snapshot ───────────▶ 계획이 필요한지 판단
                                                      prompts.py   지시문 + 상태
                                                      backend.py   추론(지금은 모의 LLM)
                                                      plan_format.py  답의 형식 검사
    계획 접수 ◀─── /fleet/agent/agent_central/plan ── 발신 필드를 채워 제출
    plan_validator.py 검증
    결정 ───────── /fleet/agent/decision ───────────▶ 거절이면 사유를 붙여 다시 묻는다(2회까지)
    수신 상태 ──── /fleet/agent/receive_state ──────▶ 격리되면 더 내지 않는다
                   /fleet/agent/agent_central/reasoning_state ◀── 추론 상태
```

메시지는 `src/ts_interfaces/msg/`에 있다: `FleetSnapshot`, `AgentPlan`, `PlanStep`, `PlanCondition`, `AgentDecision`, `AgentReceiveState`, `AgentReasoningState`, `RobotSummary`, `SlotState`, `TeamSummary`. 공통 계약(`INTERFACE_CONTRACT.md` 4.4절)의 타입을 따르되 지금 구현된 영역만 담았다.

**책임의 경계**

- LLM은 계획의 내용만 낸다. 발신자, 세션, 수신 세대, `plan_id`, `snapshot_id`는 어댑터가 채운다. LLM이 그런 값을 써 넣어도 버린다.
- 어댑터는 형식만 본다. 형식이 틀리거나 시간 제한(기본 20초)을 넘긴 답은 버리고(FALLBACK) 작업 관리에 보내지 않는다. 허용 목록에 없는 동작(바퀴 속도 등)도 여기서 걸린다.
- 내용이 옳은지는 작업 관리가 본다. Agent는 로봇에 직접 명령할 길이 없다.
- 계획에는 좌표가 없다. 등록 지점·물품·역할의 ID만 쓴다.

**snapshot_id.** 계획에 영향을 주는 내용이 바뀔 때만 오른다. 배터리 잔량 수치, 작업의 단계 이름, 통로 revision은 지문에서 뺐다. 그런 값이 바뀔 때마다 ID가 오르면 계획이 도착하기도 전에 낡은 것이 된다.

**계획을 다시 묻는 조건.** 그 팀의 대기 작업과 빈 자리가 달라졌을 때만 묻는다. 팀의 로봇이 일하는 중이거나 팀이 멈췄으면 묻지 않는다.

## 작업 관리의 검증

`plan_validator.validate(계획, snapshot)`는 ROS에 기대지 않는 순수 함수다. 순서대로 보고, 하나라도 걸리면 거절한다. 사유 코드는 계약 D-19를 따른다.

| 순서 | 사유 코드 | 거절하는 것 |
|---|---|---|
| 1 형식 | `SCHEMA_INVALID` | 필드 누락, 모르는 동작·역할, 겹친 단계 이름, 없는 단계 참조, 의존 순환, 실패 분기의 순환, 등록되지 않은 전제조건 |
| 2 최신성 | `STALE_SNAPSHOT` | 근거로 든 snapshot이 지금 것이 아니다 |
| 3 대상 | `TARGET_OUT_OF_SCOPE` | 없는 팀·작업·지점·물품, 팀 밖의 로봇, 다른 팀의 자리 |
| 4 권한 | `PERMISSION_DENIED` | 역할이 다른 로봇에게 시킴, 인계 잠금 중 주행, 적재 확인 전 운송 로봇 출발 |
| 5 근거 | `EVIDENCE_MISMATCH` | 대기 중이 아닌 작업, 작업의 것이 아닌 물품, 입고 지점이 아닌 곳에서 집기 |
| 6 전제 | `PRECONDITION_FAILED` | 비어 있지 않은 자리, 한 자리에 두 작업, 적재함 용량 초과, 잠금 없이 조작, 싣지 않은 물품 내려놓기, 고장 난 로봇, 멈춘 팀 |

검증 앞에 창구(`agent_desk.py`)가 먼저 보는 것:

| 사유 코드 | 조건 |
|---|---|
| `RECEIVER_NOT_ACTIVE` | 그 Agent가 격리돼 있다 |
| `AUTH_FAILED` | 메시지의 발신자가 그 토픽의 Agent가 아니다 |
| `STALE_GENERATION` | 수신 세대가 지금 것이 아니다 |
| `RATE_LIMITED` | 60초에 12건을 넘겼다 |

**위반과 격리.** `AUTH_FAILED`, `TARGET_OUT_OF_SCOPE`, `PERMISSION_DENIED`, `EVIDENCE_MISMATCH`, `RATE_LIMITED`는 발신자 위반으로 센다. 한 수신 세대에서 3회 쌓이면 그 Agent를 격리하고 수신 세대를 올린다. 형식 오류와 낡은 snapshot은 품질 문제라 세지 않는다. 수치는 개발 초깃값이다.

**규칙 계획.** `rule_plan(snapshot, 팀)`은 작업 관리의 규칙이 같은 상태에서 세울 계획을 같은 형식으로 만든다. Agent 계획과 견주는 기준이고, 설계가 말하는 "LLM 부재 시의 검증된 규칙 계획"의 자리다. 다만 실제 실행은 아직 이 계획 형식을 따라가지 않고 `task_manager.py`의 기존 순서로 한다.

## 검증 결과

2026-11-23 기준.

**단위 시험: 77개 통과** (검증기 43, Agent 어댑터 34). 검증기의 거절 사유마다 시험이 있고, 모의 LLM의 계획이 검증기를 통과하는지와 잘못된 답이 예상한 사유로 걸리는지를 함께 본다.

**통합 점검(`scripts/demo_agent.sh`): 12가지 통과.** 시뮬레이션 없이 작업 관리와 중앙 Agent를 실제로 띄우고 입고 사건을 낸다.

| 경우 | 확인한 것 | 결과 |
|---|---|---|
| `off` | OFF에서는 snapshot도 Agent 기록도 없다 | 통과 |
| `rule` | 정상 계획 2건이 기록되고 규칙 계획과 같다 | 통과 |
| `last_rack` | 규칙과 다른 선반을 고른 계획이 검증을 통과해 기록되고, 다르다고 남는다 | 통과 |
| `role_swap` | 싣기를 운송 로봇에게 시킴 → `PERMISSION_DENIED` 3회 뒤 격리 | 통과 |
| `other_slot` | 없는 자리에 놓음 → `TARGET_OUT_OF_SCOPE` 3회 뒤 격리 | 통과 |
| `no_confirm` | 적재 확인 없이 출발 → `PERMISSION_DENIED` 3회 뒤 격리 | 통과 |
| `malformed` | JSON이 아닌 답 → 어댑터가 버리고 작업 관리에는 0건 | 통과 |
| `wheel` | 허용되지 않은 동작 → 어댑터가 버리고 작업 관리에는 0건 | 통과 |
| `slow` | 시간 제한을 넘긴 답 → 어댑터가 버리고 작업 관리에는 0건 | 통과 |
| `spoof` | LLM이 발신자·plan_id를 써 넣음 → 어댑터의 값으로 나간다 | 통과 |
| `forged` | Agent를 거치지 않은 계획: 발신자 위조·낡은 세대·낡은 snapshot을 각각 거절, 올바른 것은 기록 | 통과 |

격리된 뒤의 수신 상태는 (QUARANTINED, 세대 2, 위반 3)이었다.

**시뮬레이션(`TS_AGENT_POLICY=last_rack scripts/demo_agent.sh --sim 2`): 1회 통과.** 전체 운송 시나리오(상자 2개, 화면 없음, NVIDIA)를 ADVISORY로 돌렸다. 모의 LLM은 일부러 규칙과 다른 선반을 고르게 했다.

| 항목 | 결과 |
|---|---|
| 운송 판정(`check_ops.py`) | 통과. 상자 2개가 `rack_A-03/L2/0`, `/1`에 놓임(오차 0.017 m, 0.016 m), 두 로봇 복귀, 추가 시도 없음, 460초 |
| 계획 | 2건 제출. 첫 계획은 `STALE_SNAPSHOT`으로 거절(제출과 동시에 상태가 바뀜), 다시 세운 계획이 기록됨 |
| Agent의 권고 | `task-0001` → `rack_A-04/L2/0` |
| 실제 배정 | `task-0001` → `rack_A-03/L2/0` (규칙이 정한 자리). 계획은 실행에 쓰이지 않았다 |
| 격리 | 0건 |

이 실행에서 드러난 것: 두 번째 상자(`task-0002`)는 계획 없이 규칙만으로 처리됐다. 중앙 Agent는 팀이 쉬고 있을 때만 다음 회차를 계획하는데, 두 번째 상자는 첫 상자를 싣는 도중에 도착했고 규칙은 그것을 같은 회차에 실었다. 회차 도중에 도착한 물품을 계획에 넣는 길은 아직 없다.

ADVISORY로 돌린 시뮬레이션은 이 1회뿐이다.

## 설계와 다른 점, 아직 없는 것

| 항목 | 설계 | 지금 |
|---|---|---|
| 추론 모델 | 미정(외부 API 또는 로컬 서버) | 모의 LLM. 실제 모델의 계획 품질·지연·한국어 지시 이해는 평가하지 않았다 |
| 발신자 인증 | SROS2 권한 + 필드 대조 | 토픽과 `sender_agent_id` 대조뿐. 실제 인증이 아니다 |
| ASSISTED | 검증된 계획을 D가 반영 | 없음. 계획은 어떤 경우에도 실행에 쓰이지 않는다 |
| 실행 직전 재검증 | 전송 전과 단계 실행 직전에 다시 검증 | 없음(실행에 쓰지 않으므로) |
| 로봇별 Agent | 조작·운송 로봇 Agent의 제안(`AgentProposal`) | 없음 |
| 보류 접수 예산 | 작업별·Agent별 상한 | 없음 |
| 격리 해제 | RECOVERY_SHADOW에서 연속 10건 통과 | 없음. 작업 관리를 다시 띄워야 돌아온다 |
| snapshot | 안전·구동·위치 건전성·조작 후보·보류·실패 사건 포함 | 팀, 로봇 가용성, 작업, 통로, 자리만 |
| 전제조건 판정 | 등록된 판정식으로 실제 판정 | 이름이 등록된 것인지만 본다 |
| 원장 영속 | snapshot_id·계획·세대를 저장해 재시작 후 이어감 | 기록만 한다. 재시작하면 1부터 다시 센다 |
| 시계 | 제안·lease는 단조 시계(CLOCK_BOOTTIME) | 빈도 제한과 추론 시간 제한만 단조 시계 |
| 관제 화면 | Agent 계획·검증 결과·격리를 표시 | 없음(토픽과 기록 파일로만 볼 수 있다) |
| 회차 도중의 재계획 | 결과를 중앙에 전달해 유한 재계획 | 없음. 싣는 도중에 도착한 물품은 계획 없이 규칙이 같은 회차에 싣는다 |
| 교착·복구·재배정 계획 | 중앙 LLM이 사건으로 재계획 | 없음. 다음 회차의 입고 계획만 세운다 |

다음에 할 만한 것:

1. 실제 모델을 하나 연결해 계획 품질과 지연을 재 본다(백엔드 하나 추가). 외부 API라면 밖으로 보낼 상태 필드부터 정한다.
2. 관제 화면에 Agent 상태(추론 상태, 최근 계획과 결정, 격리)를 표시한다.
3. 작업 관리의 실행을 계획 형식(`rule_plan`)을 따라가도록 바꾼다. ASSISTED로 가려면 먼저 필요하다.
4. 로봇별 Agent의 제안 경로(`AgentProposal`)와 집기 후보 선호.
