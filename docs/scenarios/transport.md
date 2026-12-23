# 운송·통로·인계 시나리오

[시나리오 목록](README.md) · 참여자 기호는 목록의 3절.

## TC-01 · P2 — 2대·4대 실행과 ROS 분리 (통과)

`scripts/fleet_load.sh`가 1·2·4대를 차례로 띄우고 `fleet_probe.py`가 잰다. 결과는 [../fleet.md](../fleet.md)의 2절.

```mermaid
sequenceDiagram
  participant H as 시험 스크립트
  participant G as 가제보
  participant P as fleet_probe
  participant RA as robot_N 구동 게이트
  participant RO as 다른 로봇
  H->>G: N대 생성(1, 2, 4)
  P->>G: 60초 대기 측정(RTF, 토픽 주기, TF)
  loop 로봇마다
    P->>RA: cmd_vel_request 회전 2초
    P->>RA: SetDriveLock(잠금)
    RA-->>P: actuation_state STOPPED
    P->>P: 정지까지 시간, 다른 로봇 각속도
  end
  Note over P,RO: 판정: 다른 로봇 각속도 0, 다른 로봇 이름의 TF 프레임 0
```

## TC-02 · E-01 — 자동 입고와 공동 운반 (통과)

`scripts/demo_ops.sh --headless 2`. 사람의 승인 없이 입고 사건 하나로 끝까지 간다. 판정은 `check_ops.py`(선반 위 실제 위치, 통로 상태, 추가 시도, 잠금, 복귀 위치).

```mermaid
sequenceDiagram
  participant IN as 입고 장치
  participant D as 작업 관리
  participant B as Nav2·정밀 정차
  participant R1 as robot_1 실행기
  participant C as 조작 서버
  participant R2 as robot_2 실행기
  IN->>D: 입고 사건(상자)
  D->>D: 작업 등록, 목적지 자리 예약
  D->>B: 두 로봇 입고 도크로 주행·정차
  D->>R1: 인계 잠금(두 로봇)
  D->>R2: 인계 잠금
  D->>R2: 적재 확인 EMPTY
  D->>R1: ExecuteLocalTask(집기·적재)
  R1->>C: ManipulateObject(lease)
  C-->>R1: 성공
  D->>R2: 적재 확인 STOWED
  D->>R1: 잠금 해제, 팔 접기
  D->>D: 통로 허가
  D->>B: 통로 건너 선반 앞 정차
  D->>R1: 인계 잠금, 하역·놓기
  D->>R2: 적재 확인 EMPTY
  D->>D: 재고 갱신, 작업 완료
  D->>B: 대기 위치로 복귀
```

## TC-03 — 그룹 작업 배정과 이전 배정 차단 (통과)

같은 작업·인계가 두 번 실행되지 않는지는 E-04([recovery.md](recovery.md)), 이전 배정의 결과가 막히는지는 E-33([fleet.md](fleet.md))에서 본다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant A as 실행기
  participant C as 조작 서버
  D->>A: ExecuteLocalTask(실행 ID, 배정 세대 g)
  A->>D: CheckAssignment(실행 ID)
  D-->>A: 유효(세대 g, 열린 실행)
  A->>C: ManipulateObject + lease
  Note over D: 재배정으로 세대 g+1
  A->>D: CheckAssignment(같은 실행 ID)
  D-->>A: 무효(ROBOT_NOT_ASSIGNED 또는 EXECUTION_UNKNOWN)
  A->>C: lease 철회, 팔 정지
```

## TC-04 — 장애물·센서 끊김 (일부)

통로 장애물은 `demo_recovery.sh retry`에서 본다(아래 TC-07과 같은 흐름). 센서 끊김은 구동 게이트가 명령 끊김을 막고, 작업 관리가 입력 상식 검사로 위치·적재 이상을 잡지만, 센서를 끊는 주입 시험은 없다.

```mermaid
sequenceDiagram
  participant S as 센서·위치 추정
  participant D as 작업 관리
  participant A as 구동 게이트
  S--xD: 위치·적재 입력이 끊기거나 이상
  D->>D: 입력 상식 검사(순간 이동, 기록과 다른 적재)
  D->>A: 팀 주행 정지
  Note over D: 실패로 끝나면 격리 유지, 운영자 사후 조치로만 해제
  A->>A: 주행 명령이 끊기면 스스로 정지
```

## TC-05 · E-02 — 집기 실패·물체 낙하·검출 실패 (통과)

`demo_recovery.sh retry`(첫 집기를 헛집기로), `exhaust`(집으려는 순간 상자를 없앰), `load-lost`(운송 중 상자 제거).

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant R1 as robot_1 실행기
  participant C as 조작 서버
  D->>R1: 집기·적재
  R1->>C: ManipulateObject
  C-->>R1: 실패(집게에 물체 없음)
  R1-->>D: 실패 결과
  loop 재관측 예산 3회 안에서
    D->>R1: 팔 접기, 다시 관측해 집기
    R1->>C: ManipulateObject
  end
  alt 성공
    C-->>D: 성공, 운송 계속
  else 예산 소진
    D->>D: 보류 RECOVERY_EXHAUSTED → FAILED_ISOLATED
    D->>D: 입고 지점 격리, 실패 사건 기록
  end
```

## TC-06 · E-10 — 통로 마주침 (일부)

통로 허가는 통로당 한 대다. 운송마다 쓰이지만, 두 로봇을 같은 통로에서 마주치게 만든 시험은 없다.

```mermaid
sequenceDiagram
  participant X as 로봇 X
  participant D as 작업 관리
  participant Y as 로봇 Y
  X->>D: 통로 C-01 요청
  D-->>X: 허가(C-01 OCCUPIED X)
  Y->>D: 통로 C-01 요청
  D-->>Y: 대기 또는 다른 통로
  X->>D: 통로 출구 통과(완전 이탈 확인)
  D->>D: C-01 FREE
  D-->>Y: 허가
```

## TC-07 · E-03 — 통로 차단과 위치 상실 (E-03 통과, TC-07 일부)

`demo_reroute.sh`, `demo_recovery.sh retry`. 통로 안 주행이 실패하면 통로를 `BLOCKED_UNKNOWN`으로 두고 새 허가를 내지 않는다. 위치 추정을 일부러 잃게 한 시험은 없다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant B as Nav2
  participant R2 as robot_2
  D->>R2: 통로 C-01 허가
  D->>B: C-01 통과 주행
  B-->>D: 실패(막힘)
  D->>D: C-01 BLOCKED_UNKNOWN, 새 허가 금지
  D->>D: 가중치·거리로 다른 통로 선택
  D-->>R2: C-02 허가
  D->>B: C-02 통과 주행
  B-->>D: 성공
```

## TC-13 · E-11 — 인계 구동 상호 배제 (일부)

`demo_executor.sh`(9항목)와 모든 운송. 인계 잠금 중에는 두 로봇 모두 주행 명령이 게이트에서 막힌다. 설계의 "인계 중 재관측 이동"(명시적 인계 중단 → 잠금 해제 → 이동 → 다시 잠금)은 입고 작업대에서 집기 전에만 있다(E-21, [../reobserve.md](../reobserve.md)).

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant R1 as robot_1 게이트
  participant R2 as robot_2 게이트
  participant C as 조작 서버
  D->>R1: SetDriveLock(handover)
  D->>R2: SetDriveLock(handover)
  R1-->>D: 실제 정지 확인
  R2-->>D: 실제 정지 확인
  D->>C: 조작(실행기 경유)
  loop 조작 중
    C->>C: 두 로봇 정지·잠금 감시
  end
  Note over R2: 이 동안 들어온 주행 명령은 버린다
  alt 상대 상태가 만료됨
    C->>C: 조작 중단
  end
  D->>R1: 잠금 해제
  D->>R2: 잠금 해제
```

## TC-14 · E-12 — 적재 감시 (일부)

`demo_recovery.sh load-lost`. 적재함 자리마다 빔 센서로 본다. 판정을 못 하는 상태(UNKNOWN)가 3초 넘으면 `LOAD_UNKNOWN` 보류, 사라지면 `LOAD_LOST`. 일시 해제를 일부러 만든 시험은 없다.

```mermaid
sequenceDiagram
  participant L as robot_2 적재 감시
  participant R2 as robot_2 게이트
  participant D as 작업 관리
  L->>L: 운송 중 자리별 감시
  alt 잠깐 판정 불가
    L-->>D: UNKNOWN
    D->>D: 3초 유예, STOWED로 돌아오면 계속
  else 물품이 사라짐
    L->>R2: 스스로 구동 잠금(load_lost)
    L-->>D: LOST
    D->>D: 보류 LOAD_LOST, 정지 확인
    D->>D: FAILED_ISOLATED, 실패 사건(물품 LOST)
  end
```

## E-06 — 위치·센서 상태 만료 (일부)

작업 관리의 입력 상식 검사(`input_guard.py`)가 등록되지 않은 발행자, 순간 이동한 위치, 기록과 다른 적재를 잡는다(11-29 시험). 상태 메시지가 오래된 경우의 주입 시험은 없다.

```mermaid
sequenceDiagram
  participant F as 가짜 발행자
  participant D as 작업 관리
  participant A as 구동 게이트
  F->>D: 순간 이동한 위치(또는 거짓 적재·저전력)
  D->>D: 발행자·내용 검사 실패
  D->>D: INPUT_UNTRUSTED 보류
  D->>A: 팀 주행 정지
  Note over D: 실패로 끝나면 격리, 운영자 사후 조치가 실제 상태를 대조해 해제
```

## E-31 — 반복 입고와 배치 결과 (일부)

입고 장치가 같은 사건을 다시 보내도 작업을 하나만 만든다(작업 관리 재시작 시험). 놓은 뒤 실제 배치를 확인하는 것은 적재 판정 EMPTY와 판정기의 실제 위치뿐이다. 배치 결과 유실 주입은 없다.

```mermaid
sequenceDiagram
  participant IN as 입고 장치
  participant D as 작업 관리
  IN->>D: 입고 사건 ev-1(box_001)
  D->>D: task-0001 등록, 자리 예약
  IN->>D: 같은 사건 ev-1 재전송
  D->>D: 이미 있는 사건, 무시
  IN->>D: 선반에 놓인 box_001의 새 입고
  D-->>IN: 거절(이미 배치됨)
```

## E-32 — 지도·지점 변경 (일부)

배치 파일을 고치고 `/fleet/layout/reload`를 부르면 작업 관리가 다시 읽는다. 좌표가 바뀐 지점은 revision이 오르고, 쓰지 않을 지점은 지우지 않고 비활성으로 둔다. 진행 중인 작업은 다음 단계 앞에서 새 값으로 다시 확인한다. 규칙과 사용법은 [../locations.md](../locations.md)에 있다.

```mermaid
sequenceDiagram
  participant O as 운영자
  participant D as 작업 관리
  participant T as 팀 루프
  participant E as Agent
  O->>D: 배치 수정 후 /fleet/layout/reload
  D->>D: 삭제·팀·통로 변경이면 거절(아무것도 바꾸지 않음)
  D->>D: 바뀐 지점 revision 올림, snapshot 갱신
  T->>D: 내리기 전 목적지 확인
  alt 같은 팀에 빈 자리 있음
    D->>T: 예약 옮김(reservation_moved)
  else 없음 또는 입고 지점 비활성
    D->>T: 팀 보류 LOCATION_INACTIVE
  end
  E->>D: 계획·제안(옛 revision, 비활성 지점, 좌표)
  D-->>E: 거절(STALE_SNAPSHOT, PRECONDITION_FAILED, 형식 오류)
```

- 확인한 것:
  - 단위 시험(지점 장부, 목적지 다시 맞추기, 계획·제안 검증, 좌표 거절).
  - 작업 관리만 띄운 다시 읽기(비활성 r2 → 재활성 r3, 팀 구성 변경 거절, 2026-12-16).
  - Isaac 운송 2개(2026-12-16): box_001이 운반을 시작한 직후 목적지 `rack_A-03/L2/0`을 비활성으로 다시 읽자(r2), 도착 전에 같은 선반의 `rack_A-03/L2/2`로 예약을 옮겼고(`reservation_moved`) 두 상자 모두 자리에서 수평 3 cm 안으로 들어갔습니다.
- 남은 것:
  - 옮길 자리가 없을 때 `LOCATION_INACTIVE` 보류의 시뮬레이션 재현.
  - 지점 이동·대기 제안의 실행(지금은 검증 뒤 기록만).
