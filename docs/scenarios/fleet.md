# Fleet 시나리오

[시나리오 목록](README.md) · 자세한 것은 [../fleet.md](../fleet.md). P2는 [transport.md](transport.md)의 TC-01.

## 로봇 상태 (공통)

```mermaid
stateDiagram-v2
  [*] --> AVAILABLE: 팀 자리에 없음(예비)
  [*] --> ASSIGNED: 팀 자리에 앉음
  AVAILABLE --> ASSIGNED: 같은 역할의 자리를 이어받음(세대 +1)
  ASSIGNED --> FAULT: 고장 판정, 교체됨
  FAULT --> FAULT: 실행기가 다시 떠도 유지
```

고장 로봇을 다시 예비로 돌리는 절차는 없다(작업 관리를 새 상태로 띄워야 한다).

## P3 — 4대 활성 중 한 쌍 작업 (통과)

`scripts/demo_fleet.sh`의 A 앞부분. 네 대의 실행기·Nav2가 모두 뜨고 team_1만 일한다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant T1 as team_1(robot_1, robot_2)
  participant SP as 예비(robot_3, robot_4)
  loop 1초마다
    D->>T1: 실행기 핑, Nav2, 게이트 상태
    D->>SP: 실행기 핑, Nav2, 게이트 상태
  end
  D->>T1: 운송(상자 2개)
  Note over SP: 대기 위치에서 움직이지 않음(0.00 m)
  D->>D: /fleet/robots 게시
```

## P4 · E-33 ① — 빈 운송 로봇 고장과 예비 투입 (통과)

robot_2가 빈 채로 입고 도크로 가는 중 실행기를 SIGKILL(12-02).

```mermaid
sequenceDiagram
  participant H as 시험 스크립트
  participant D as 작업 관리
  participant G2 as robot_2 게이트
  participant X2 as robot_2 실행기
  participant R4 as robot_4
  participant R1 as robot_1
  H->>X2: SIGKILL
  D->>X2: QueryExecution 핑
  X2--xD: 3초 무응답
  D->>D: 2초 유예 뒤 고장 판정
  D->>D: ROBOT_FAULT 보류(team_1)
  D->>G2: SetDriveLock(fault)
  G2-->>D: 잠금 수락, 실제 정지
  D->>D: 교체 조건(물품 0, 통로 밖, 허가 없음, 정차 자세에서 1 m 넘게)
  D->>R4: 예비 조건(위치, 정지, 실행기, Nav2, 전원)
  D->>D: 열린 실행 철회, 자리 robot_2 → robot_4, 세대 2
  D->>D: 보류 RELEASED(7.5초)
  D->>R4: 같은 회차 이어 감(trip_resume)
  D->>R1: 입고 도크 작업 계속
  Note over R4,R1: 상자 2개 선반에(0.020, 0.022 m)
```

## P4 · E-33 ③ — 고장 로봇 복귀 (통과)

A 뒤 robot_2의 실행기를 다시 띄웠다.

```mermaid
sequenceDiagram
  participant H as 시험 스크립트
  participant X2 as robot_2 실행기(새)
  participant D as 작업 관리
  H->>X2: 다시 띄움
  D->>X2: 핑 응답 있음
  D->>D: FAULT 유지(자동 복귀 없음)
  H->>D: CheckAssignment(robot_2, 옛 실행 ID)
  D-->>H: valid=False, ROBOT_NOT_ASSIGNED:FAULT
  Note over D: /fleet/robots: robot_2 FAULT, robot_4 team_1
```

## P4 · E-33 ② — 물품을 실은 운송 로봇 고장 (통과)

robot_2가 상자 2개를 싣고 통로 C-03을 지나는 중 실행기를 SIGKILL.

```mermaid
sequenceDiagram
  participant H as 시험 스크립트
  participant D as 작업 관리
  participant G2 as robot_2 게이트
  H->>D: (robot_2 실행기 SIGKILL)
  D->>D: 고장 판정, ROBOT_FAULT 보류
  D->>G2: SetDriveLock(fault), 정지 확인
  D->>D: 교체 조건 검사
  Note over D: 걸림: 물품 2개, 통로 C-03 안, C-03 허가 보유
  D->>D: SUBSTITUTION_REFUSED
  D->>D: FAILED_ISOLATED, 팀 격리, 실패 사건
```

## 조작 로봇 교체 (미시험)

모델과 조건은 같지만 MoveIt·조작 서버·인식이 robot_1에만 뜬다. robot_3이 자리를 이어받아도 조작을 할 수 없어 시험하지 않았다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant R3 as robot_3
  D->>D: robot_1 고장, 교체 조건 충족
  D->>R3: 자리 이어받음(세대 +1)
  D->>R3: 집기(ExecuteLocalTask)
  Note over R3: 조작 서버가 없어 실패(지금 구성)
```

## P5 — 4대 상태를 쓰는 Agent (미구현)

중앙·로봇별 Agent에 4대 상태를 주고 추론 동시성이 제어·센서 지연에 주는 영향을 재는 단계다. 예비 투입 때 Agent 생성·문맥 이관은 설계에서도 미정이다.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant E as 중앙 Agent
  participant L as 로봇별 Agent x4
  D->>E: 4대 snapshot
  D->>L: 로봇별 snapshot
  par 동시 추론
    E->>D: 계획
  and
    L->>D: 의견
  end
  D->>D: 제어·센서 지연 측정
```

## P6 — 두 쌍의 복수 작업 (미구현)

team_1과 team_2가 함께 일하고 통로·충전 자리를 다툰다. 두 쌍이 모두 일하면 즉시 쓸 예비가 없다(설계: 6대가 필요).

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant T1 as team_1
  participant T2 as team_2
  D->>T1: 작업
  D->>T2: 작업
  T1->>D: 통로 C-02 요청
  T2->>D: 통로 C-02 요청
  D-->>T1: 허가
  D-->>T2: 대기 또는 다른 통로
  Note over D: 장애·반복·장시간에서 누적 부하 측정
```
