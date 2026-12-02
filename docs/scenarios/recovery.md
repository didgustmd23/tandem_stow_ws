# 실행 원장·lease·재시작 시나리오

[시나리오 목록](README.md) · 자세한 것은 [../ledger.md](../ledger.md), [../lease.md](../lease.md), [../supervisor.md](../supervisor.md).

## E-04 — 실행 응답 유실과 재전송 (통과)

`TS_INJECT_LOST_RESPONSES=3 scripts/demo_ops.sh`. 작업 관리가 처음 세 번의 수락 응답을 잃은 것으로 친다. 조작 8건 = 조작 서버가 시작한 goal 8건(11-30).

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant A as 실행기
  participant C as 조작 서버
  D->>A: ExecuteLocalTask(실행 ID x)
  A->>C: ManipulateObject
  A--xD: 수락 응답(유실)
  D->>A: QueryExecution(x)
  A-->>D: 진행 중 또는 결과
  Note over D: 다시 보내지 않고 결과로 이어 감
  D->>A: 같은 x 재전송(시험)
  A-->>D: 기록된 결과만(새 동작 없음)
```

## E-08 · TC-17 — D 재시작과 이전 배정 (통과)

운송 중(상자 둘을 싣고 도크를 떠나는 중) 작업 관리를 죽이고 5초 뒤 다시 띄웠다(11-29).

```mermaid
sequenceDiagram
  participant H as 시험 하네스
  participant D as 작업 관리(새)
  participant F as 상태 파일
  participant A as 구동 게이트(두 로봇)
  participant X as 실행기
  H->>D: 다시 띄움
  D->>F: 읽기(작업, 통로, 실은 물품, 열린 실행, 보류)
  D->>D: 일하던 중인가(실은 물품, 결과 모르는 실행)
  D->>A: restart 잠금(먼저 세움)
  D->>X: QueryExecution(열린 실행)
  X-->>D: 실제 결과(기록만)
  D->>D: 보류 → FAILED_ISOLATED, 작업 FAILED
  Note over D: 아무 명령도 다시 보내지 않음
  X->>D: 옛 실행의 CheckAssignment
  D-->>X: 무효
```

## E-15 — 새 task_id로 같은 물품 재시도 (통과)

실패한 물품을 새 입고로 다시 등록하면 작업은 생기고 시작은 막힌다. 물품별 추가 시도 예산 승계는 단위 시험으로 확인했다.

```mermaid
sequenceDiagram
  participant IN as 입고 장치
  participant D as 작업 관리
  IN->>D: box_001 새 입고(새 task_id)
  D->>D: task-0003 등록
  D->>D: 후속 작업 승인 검사
  D-->>D: 막음(box_001이 실패 사건에 걸려 있다)
  Note over D: 예산은 물품 ID로 이어받는다(초기화 없음)
```

## E-16 — sim time 정지·역행·RTF 이탈 (통과)

운송 중 가제보 일시정지 20초와 물리 배율 0.3 20초를 넣은 운송 2상자가 통과했다(2026-12-02). 역행은 가짜 `/clock`으로 시험했다. 자세한 것은 [../time.md](../time.md). 실행 직전 상태 revision 재검사는 없다.

```mermaid
sequenceDiagram
  participant G as 가제보 /clock
  participant M as 시계 감시
  participant D as 작업 관리
  participant A as 실행기·구동 게이트
  participant E as Agent
  G--xM: 정지·역행·RTF 이탈
  M->>D: TimeValidity(PAUSED 등), 1초마다
  M->>A: TimeValidity
  A->>A: 주행 차단(time), 새 조작·잠금 해제·첫 lease 거절
  D->>D: 보류 TIME_INVALID, 새 단계 막음
  E->>D: 무효 중 계획·제안
  D-->>E: 거절(TIME_INVALID)
  G->>M: 다시 진행
  M->>M: 측정 창 5초를 새로 채움(UNKNOWN)
  M->>D: VALID
  D->>D: 구동 상태·적재 판정을 새로 받은 뒤 RELEASED
```

## E-17 — 같은 시도의 재전송 (통과)

바깥 프로세스가 실행기를 직접 부른 시험(11-30).

```mermaid
sequenceDiagram
  participant P as 바깥 프로세스
  participant A as 실행기
  participant D as 작업 관리
  P->>A: 팔 접기(모르는 실행 ID)
  A->>D: CheckAssignment
  D-->>A: EXECUTION_UNKNOWN
  A-->>P: 거절(ERROR_ASSIGNMENT_INVALID)
  P->>A: 같은 ID, 같은 인자
  A-->>P: 기록된 결과만
  P->>A: 같은 ID, 다른 인자
  A-->>P: ERROR_DUPLICATE_REQUEST
```

## E-19 — 조작 중 D 단절 (통과)

목적지에서 집는 도중 작업 관리를 죽였다(11-30). lease 순서의 전체 그림은 설계의 `ax-lease`.

```mermaid
sequenceDiagram
  participant D as 작업 관리
  participant A as 실행기
  participant C as 조작 서버
  A->>C: lease FIRST 발급(상한 2초, D 권한 안)
  loop 0.5초마다
    C->>A: lease RENEW
    A->>D: CheckAssignment
    D-->>A: 유효
  end
  Note over D: 작업 관리 종료
  A->>D: CheckAssignment
  D--xA: 응답 없음
  A->>A: 3.0초 뒤 권한 잃음
  A->>C: lease 철회
  C->>C: 팔 정지(집게는 그대로)
```

## E-20 — 비핵심 노드·D·감독기 종료 (통과)

12-02, `docs/supervisor.md`의 5절. 공용 감독기는 D의 허가를 받고 다시 띄운다.

```mermaid
sequenceDiagram
  participant S as 공용 감독기
  participant N as 비핵심 노드(인식 등)
  participant D as 작업 관리
  participant H as 시험 하네스
  N--xS: 죽음(또는 그래프에서 5초 사라짐)
  S->>D: SupervisorRestart REQUEST
  D->>D: NODE_RESTART 보류, 실제 정지 확인
  D-->>S: READY(예산 안)
  S->>N: 다시 띄움(원장에 기록)
  S->>D: STARTUP
  D->>D: 보류 RELEASED
  Note over S,D: 예산 3회/600초를 넘으면 FAILED, 팀 격리
  H--xD: D 종료
  Note over S: D가 없는 동안 비핵심 노드를 띄우지 않음
  H->>D: 다시 띄움(하네스 예산 안)
```

## E-21 — 인계 중 이동 재관측 (일부)

입고 작업대에서 집기 전(집게가 빈 때)의 재관측 이동은 시험했다(2026-12-02, 조작 로봇 정차 −0.13 m 주입, 통과). 물체를 든 채 옮기는 경우, 목적지에서의 재관측 이동, 예산 소진은 시뮬레이션으로 하지 않았다. 자세한 것은 [../reobserve.md](../reobserve.md).

```mermaid
sequenceDiagram
  participant C as 조작 서버
  participant A as 실행기
  participant D as 작업 관리
  participant B as 정밀 정차
  C-->>A: NEED_REOBSERVATION_MOVE(인식 위치), 로컬 작업 종료
  A-->>D: 조작 결과(집게 비었음)
  D->>A: 팔 접기
  D->>D: 재관측 이동 예산(2회)·거리(0.35 m) 확인, 인계 중단 기록
  D->>A: 인계 잠금 해제(팔 접힘 확인)
  D->>B: 조작 로봇만 새 자리로 정차
  D->>A: 다시 잠금(실제 정지), 새 집기
```

## E-22 — boot_id 변경·절전 복귀 (미구현)

감독기 원장은 프로세스 신원에 boot_id를 넣어 대조한다(재부팅 뒤 옛 PID를 이어받지 않음). 절전 복귀·RTF 이탈 때의 예산 차감과 시계 불신 동결은 없다. 아래는 설계가 기대하는 흐름이다.

```mermaid
sequenceDiagram
  participant W as WSL2 호스트
  participant D as 작업 관리
  participant L as 원장
  W->>W: 절전 뒤 복귀(boot_id 같음) 또는 재부팅(boot_id 바뀜)
  D->>L: 마지막 단조 시각·boot_id 대조
  alt 시계를 믿을 수 없음
    D->>D: 동결(새 실행 금지)
  else 공백 확인
    D->>L: 공백을 한 번만 차감
  end
```
