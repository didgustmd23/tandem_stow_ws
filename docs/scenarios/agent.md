# Agent·ML 시나리오

[시나리오 목록](README.md) · 자세한 것은 [../agent.md](../agent.md), [../auth-design.md](../auth-design.md), [../ml.md](../ml.md).

지금 Agent는 ADVISORY다. 계획과 의견은 검증해 기록할 뿐 실행에 쓰지 않는다(시뮬레이션 시험용 모드의 후보 선호만 예외).

## TC-09 — AI 정상 제안 (통과)

`scripts/demo_agent.sh`의 `rule`, `last_rack`, `robot_prefer` 등(시뮬레이션 없이 21가지).

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant E as 중앙 Agent
  D->>E: snapshot(팀, 작업, 통로, 자리)
  E->>D: 계획(snapshot ID, 단계)
  D->>D: 창구 검사(격리, 발신자, 세대, 빈도)
  D->>D: 검증기 6단계(형식~전제)
  alt 통과
    D->>D: 기록, 규칙 계획과 비교
  else 거절
    D->>D: 사유 코드 기록, 위반이면 횟수 셈
  end
  Note over D: 실제 배정은 규칙이 정한다
```

## TC-10 · E-07 — AI 오작동·응답 지연 (통과)

`demo_agent.sh`의 `malformed`, `wheel`, `slow`, `role_swap` 등. 운송은 규칙으로 계속된다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant E as Agent 어댑터
  participant L as LLM
  E->>L: 추론 요청
  alt 무응답·시간 초과
    L--xE: 없음
    E->>E: 버림(작업 관리에 0건)
  else JSON 아님·허용 밖 도구
    L-->>E: 비정상 답
    E->>E: 버림
  else 권한 위반 계획
    E->>D: 계획
    D-->>E: PERMISSION_DENIED
    Note over D: 한 세대에 3회면 그 Agent 격리, 세대 +1
  end
  D->>D: 규칙으로 작업 계속
```

## TC-11 — ML 모델 오류 (일부)

이동시간 예측은 모델이 없거나 입력이 학습 범위 밖이면 선형식으로 돌아간다. 다른 ML 결과는 운영에 쓰지 않아 돌아갈 것이 없다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant M as 이동시간 예측
  D->>M: 구간 예측 요청
  alt 모델 있음, 입력 범위 안
    M-->>D: 선형식 + XGBoost 보정
  else 모델 없음 또는 범위 밖
    M-->>D: 선형식만
  end
  Note over D: 예측은 기록만 한다(배정에 쓰지 않음)
```

## TC-12 · E-14 — AI 적용 전후 비교 (일부)

인증이 없어 ASSISTED는 없다. 시뮬레이션 시험용 모드(`TS_SIM_APPLY_CANDIDATES`)로 후보 선호를 집기에 반영한 것과 관측만 한 대조군을 같은 시드로 견줬다(대조군 1/3, 반영 3/3 통과).

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant C as 조작 서버
  participant G as 집기 후보 게시
  participant E as 조작 로봇 Agent
  D->>C: 관측만(OPERATION_OBSERVE, 2.5초 머묾)
  C->>G: 상자 인식 결과
  G->>E: 후보 묶음(확률)
  E->>D: 후보 선호(aligned)
  D->>D: 검증해 받아 둠
  alt 반영(시험 모드)
    D->>C: 집기 Goal + 후보 ID
  else 대조군
    D->>C: 집기 Goal(후보 없음)
  end
  C->>C: 지금 인식으로 최종 선택
```

## E-23 — Agent ID 사칭 (통과)

`forged`, `robot_forged`, `check_auth.py`. 토픽과 메시지의 `sender_agent_id`를 대조하고, 보안을 켜면(`TS_SECURITY=1`) SROS2 권한이 남의 경로 쓰기와 보안을 끈 프로세스를 막는다(2026-12-02, [../agent-auth.md](../agent-auth.md)).

```mermaid
sequenceDiagram
  participant P as 위조 발신자
  participant D as 작업 관리
  P->>D: robot_1 Agent 토픽에 다른 발신자 ID
  D-->>P: AUTH_FAILED
  P->>D: 낡은 수신 세대
  D-->>P: STALE_GENERATION
  P->>D: 다른 로봇 대상 의견
  D-->>P: TARGET_OUT_OF_SCOPE
  Note over P,D: 보안을 켜면 남의 Agent 경로에 쓰는 것 자체를 SROS2가 막음
```

## E-24-A — Agent의 보류·재검토 (통과)

ASSISTED(인증 `VERIFIED`)에서 Agent의 보류 요청이 실제 팀 보류가 된다. ADVISORY에서는 지금처럼 기록만 한다. 규칙은 [holds.md](../holds.md) 3절. 가제보 저전력 시연(`TS_SECURITY=1 TS_AGENT_MODE=ASSISTED scripts/demo_power.sh`)에서 인증 `VERIFIED`, 보류 요청 → HELD → 재검토 → RELEASED, 상자 2/2를 확인했다(2026-12-16, 1회). 120초 시한과 남의 보류 거절은 단위 시험으로 확인했다.

```mermaid
sequenceDiagram
  participant E as Agent(인증됨)
  participant D as 작업 관리
  E->>D: REQUEST_HOLD(근거 상태)
  D->>D: 발신 권한·모드·수신 상태·근거·예산 검사
  D->>D: 팀 보류(출처 AGENT)
  D-->>E: ACCEPTED(hold_id), snapshot의 holds에 보임
  E->>D: REQUEST_RESUME_REVIEW(hold:<id>)
  alt 같은 자리가 건 진행 중 보류
    D->>D: 사유·재개 조건 재판정(Agent가 풀지 않음)
  else 남의 보류·끝난 보류
    D-->>E: PRECONDITION_FAILED
  end
  opt 120초 동안 요청 없음
    D->>D: 한 번 재판정: 풀렸으면 RELEASED, 아니면 FAILED
  end
```

## E-25 — 후보 의견 없음·지연 (일부)

집기는 의견을 오래 기다리지 않는다. 시험 모드에서만, 관측이 끝났는데 의견이 아직 없으면 짧게(`preference_wait_s`, 기본 3초) 더 기다린다. Agent가 ACTIVE가 아니거나 의견이 낡았으면(근거 묶음이 지금 것과 다름) 기다리지 않고 바로 기본 전략으로 집는다. 그 뒤에 온 의견은 이번 집기에 쓰지 않고, 실행 중에는 바꾸지 않는다. 기다린 시간은 `candidate_preference` 기록의 `waited_s`에 남는다.

짧게라도 기다리는 이유: 조작 로봇 Agent의 추론(관측 영상을 함께 보는 모델은 몇 초 걸린다)이 관측 자세에 머무는 시간(2.5초)보다 조금 늦게 끝날 수 있다. 상한이 있어서 Agent가 멈추거나 느려도 집기는 그 시간 안에 기본 전략으로 넘어간다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant E as 조작 로봇 Agent
  participant C as 조작 서버
  D->>C: 관측
  C-->>D: 관측 끝
  opt 의견이 아직 없음(ACTIVE, 낡지 않음)
    D->>D: 최대 preference_wait_s(3초) 기다림
  end
  alt 유효한 의견 있음(ACTIVE, 같은 장면)
    D->>C: 집기 Goal + 의견
  else 없음, 대기 시간 넘김, 만료, 격리
    D->>C: 기본 전략으로 집기
  end
  E->>D: 늦게 온 의견
  D->>D: 이번 집기에는 쓰지 않음
```

## E-26 — 인증 미완료·shadow (일부)

`check_auth.py` G1·G2·H: 인증이 NONE·ENFORCED면 ASSISTED 요청을 거절하고 VERIFIED면 받는다(2026-12-02). 격리·shadow 중 ASSISTED 거절은 따로 시험하지 않았다([../auth-design.md](../auth-design.md)의 6절). 아래는 설계가 기대하는 흐름이다.

```mermaid
sequenceDiagram
  participant OP as 운영자
  participant D as 작업 관리
  participant E as Agent
  OP->>D: ASSISTED 요청
  alt auth_state가 VERIFIED 아님
    D-->>OP: ADVISORY로 유지, 사유 기록
  else VERIFIED
    D->>D: ASSISTED
  end
  E->>D: 격리 중(RECOVERY_SHADOW) 제안
  D->>D: 검증만, 실행 효과 0건
```

## E-34 — 중앙 전체 계획·교착 (미구현)

중앙 Agent는 쉬는 팀의 다음 회차 입고 계획만 세운다. 교착·복구·재배정 재계획은 없다. 아래는 설계가 기대하는 흐름이다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant E as 중앙 Agent
  participant L as 로컬 Agent
  D->>E: 교착 사건
  E->>D: 전체 재계획
  L->>D: 상충 의견
  D->>D: 중앙 계획 하나만 검증·실행
  alt 재계획 횟수 초과 또는 LLM 무응답
    D->>D: 규칙 계획 또는 실패 종료
  end
```
