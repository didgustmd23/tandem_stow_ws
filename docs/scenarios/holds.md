# 보류·실패 종료 시나리오

[시나리오 목록](README.md) · 보류의 상태와 사유는 [../holds.md](../holds.md).

## 보류 수명주기 (공통)

모든 보류가 이 상태 머신을 따른다. 아래 시나리오의 다이어그램은 이 가운데 한 경로다.

```mermaid
stateDiagram-v2
  [*] --> HOLD_PENDING: 사유 발생
  HOLD_PENDING --> HELD: 팔 동작 끝, 실제 정지 확인
  HOLD_PENDING --> RECHECK: 30초 안에 정지 미확인
  HELD --> RECHECK: 5초마다(운영자 보류는 재검토 요청 때)
  RECHECK --> RELEASED: 사유 해소와 재개 조건
  RECHECK --> HELD: 미충족, 예산 하나 씀
  RECHECK --> FAILED_ISOLATED: 복구 미지원 또는 예산 소진
  RELEASED --> [*]
  FAILED_ISOLATED --> [*]: 실패 사건, 격리
```

## TC-08 — 운영자 보류·재검토·재개 (통과)

운송 중 운영자 보류를 걸고, 실행 중 작업 취소가 거절되는지 본 뒤 재검토로 재개했다(11-29).

```mermaid
sequenceDiagram
  participant OP as 운영자
  participant D as 작업 관리
  participant R2 as robot_2 게이트
  OP->>D: RequestHold(team_1)
  D->>R2: 주행 정지(진행 중 팔 동작은 끝까지)
  R2-->>D: 실제 정지
  D->>D: HELD
  OP->>D: CancelTask(실행 중 작업)
  D-->>OP: 거절
  OP->>D: RequestResumeReview
  D->>D: RECHECK: 정지, 조작 없음, 적재 일치
  D->>D: RELEASED
  D->>R2: 주행 다시 보냄
```

## TC-15 — 복구 소진과 독립 후속 작업 (통과)

`demo_recovery.sh exhaust`. 두 번째 상자가 사라져 재관측 예산을 다 쓰면, 사람 응답 없이 실패 종료한다. 첫 상자는 배달된다. 지금 배치는 팀마다 입고 지점이 하나라 그 팀의 독립 후속 작업은 없다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant R1 as robot_1 실행기
  participant N as 알림(/fleet/failures)
  D->>R1: box_002 집기
  R1-->>D: 실패(물체 없음) x 3
  D->>D: 보류 RECOVERY_EXHAUSTED
  D->>D: FAILED_ISOLATED, 입고 지점 IB-01 격리
  D->>N: 실패 사건(POST_REVIEW_REQUIRED)
  D->>D: 후속 작업 승인 검사
  Note over D: 격리된 입고 지점의 작업은 시작하지 않음(follow_up_blocked)
```

## TC-16 — 공유 로봇 고장·정지 확인 불가 (일부)

전체 정지와 물품을 실은 로봇의 고장(E-33 B)은 시험했다. 정지 확인이 실패하는 경우를 주입한 시험은 없다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant R2 as robot_2 게이트
  participant OP as 운영자
  D->>R2: 정지 요청
  alt 실제 정지 확인
    R2-->>D: STOPPED
    D->>D: HELD
  else 확인 못 함
    D->>D: RECHECK, 이동 차단 유지
    D->>D: 성공으로 보고하지 않음
  end
  OP->>D: 전체 정지(SafeStop)
  D->>R2: safe_stop 잠금(모든 로봇)
  Note over D: /fleet/mode SAFE_STOP
  OP->>D: 사후 조치 safe-stop(사유)
  alt 모든 로봇 실제 정지
    D->>R2: safe_stop 잠금만 해제
    D->>D: NORMAL, 새 작업 승인
  else 움직이거나 확인 못 함
    D-->>OP: 거절(남은 이유)
  end
```

## TC-18 — 알림 수신자 부재·사후 조치 (통과)

실패 처리는 사람의 응답을 기다리지 않는다. 사람이 나중에 현장을 확인하고 사후 조치를 요청하면, 작업 관리가 실제 상태를 대조해 맞는 것만 푼다([../holds.md](../holds.md)의 5절). 다 쓴 예산은 다시 주지 않고, 다시 운반하는 것은 새 회차다. `demo_recovery.sh exhaust` 뒤 `scripts/post_action.py`로 시험했다(2026-12-02). 재등록(물체에 새 ID를 주고 위치를 다시 확인)은 아직 없다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant N as 알림
  participant OP as 운영자
  participant S as 작업대 센서
  D->>N: 실패 사건(POST_REVIEW_REQUIRED)
  Note over OP: 응답 없음
  D->>D: 실패 종료 완료, 격리 유지
  OP->>D: 사후 조치 failure fail-0001(사유)
  D->>S: 점유 값 확인
  alt 값 없음·물체 있음
    D-->>OP: 입고 지점 남김(이유)
  else false
    D->>D: 로봇·입고 지점 격리 해제, 사건에 사후 조치 기록
    D->>D: 팀 루프 다시 띄움(새 입고만)
  end
  Note over D: 실패한 작업은 FAILED 그대로
```

## E-05 — 보유 상태 불명확 (일부)

`LOAD_UNKNOWN` 보류. 단위 시험으로만 확인했다.

```mermaid
sequenceDiagram
  participant L as 적재 감시
  participant D as 작업 관리
  L-->>D: UNKNOWN 3초 넘게
  D->>D: 보류 LOAD_UNKNOWN, 주행 정지
  loop 재판정 6회(약 30초)
    D->>L: 상태 확인
  end
  alt STOWED로 돌아옴
    D->>D: RELEASED, 운송 계속
  else 계속 모름
    D->>D: FAILED_ISOLATED(완료로 처리하지 않음)
  end
```

## E-09 — 보류 중 Agent의 재검토 요청 (통과)

ASSISTED에서 Agent가 자기 자리가 건 보류에 `REQUEST_RESUME_REVIEW`를 보내면 작업 관리가 사유와 재개 조건을 다시 판정한다. Agent가 직접 풀지 않는다. 가제보 저전력 시연에서 충전이 끝나 사유가 풀린 뒤 재검토 → 해제를 확인했다(2026-12-16, 1회). 미충족이면 보류 유지, 남의 보류 거절은 단위 시험으로 확인했다.

```mermaid
sequenceDiagram
  participant E as Agent
  participant D as 작업 관리
  E->>D: REQUEST_RESUME_REVIEW(보류 ID)
  D->>D: 재개 조건 재판정
  alt 미충족
    D-->>E: 보류 유지
  else 충족
    D->>D: RELEASED(Agent가 직접 풀지 않음)
  end
```

## E-13 — 상충 요청과 Agent 보류 (일부)

ASSISTED에서 로봇별 Agent의 보류 요청은 팀 보류가 되어 다음 단계를 막는다. 진행 중인 팔 동작은 끊지 않고, 진행 중인 주행은 취소해 세운다. 옛 snapshot에 근거한 제안은 거절한다(단위 시험). 운송 로봇을 안전 대기 지점으로 보내는 것은 없다(그 자리에 세운다). 아래는 설계가 기대하는 흐름이다.

```mermaid
sequenceDiagram
  participant E as Agent
  participant D as 작업 관리
  participant C as 조작 서버
  participant R2 as robot_2
  E->>D: 보류 요청(팔 동작 중)
  D->>D: 다음 단계 차단
  Note over C: 진행 중 팔 동작은 임의로 취소하지 않음
  D->>R2: 안전 대기 지점 정지 또는 제어 정지
  E->>D: 옛 revision의 이동 요청
  D-->>E: 거절
```

## E-18 — 보류 사유별 수명주기 (일부)

사유별 수명주기(위 상태 머신, 재판정 상한, 운영자 보류 30분 기한)는 있다. shadow 경로와 "D 검증기 3종 거절과 Agent 출력 검사의 분리 판정"은 없다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  D->>D: 보류 사유 등록(사유별 복구 규칙)
  alt 복구 가능한 사유(LOAD_UNKNOWN, OPERATOR_HOLD, NODE_RESTART, ROBOT_FAULT)
    D->>D: 조건 충족 시 RELEASED
  else 기한·상한 초과
    D->>D: FAILED_ISOLATED
  else 복구 없는 사유(LOAD_LOST, INPUT_UNTRUSTED)
    D->>D: 바로 FAILED_ISOLATED
  end
```

## E-24-R — D 규칙의 보류와 격리 (일부)

`load-lost`, `exhaust`, E-33 B(교체 거절)에서 LLM 없이 시험했다. 통신 무응답에 따른 `COMMUNICATION_LOST` 경로는 없다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant A as 실행 계층
  participant K as 통로
  D->>D: 규칙이 모순·복구 불가 감지
  D->>A: 정지 요청
  alt 경계 확인 실패
    D->>D: RECHECK, 이동 차단
  end
  D->>D: FAILED_ISOLATED
  D->>A: 종료·인계 잠금 확인(풀지 않음)
  K->>D: 완전 이탈 관측
  D->>K: 그 통로만 해제
  Note over D,K: 막힌 통로(BLOCKED_UNKNOWN)는 운영자 사후 조치로만 FREE(모든 로봇이 밖일 때)
```
