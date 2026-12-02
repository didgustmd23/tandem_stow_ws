# 실행 lease와 중복 실행 막기 (설계 5단계의 둘째 항목)

설계 [INTERFACE_CONTRACT.md](../../ax_ws/docs/design/INTERFACE_CONTRACT.md) 5.1~5.3절(실행 원장·중복 요청·실행 lease)과 [DETAILED_DESIGN.md](../../ax_ws/docs/design/DETAILED_DESIGN.md) 7.11절을 실행기(A, `ts_executor/task_executor`)와 조작 서버(C, `ts_manipulation`)에 넣은 것이다. 작업 관리(D) 쪽 실행 ID는 [ledger.md](ledger.md). 시험 항목은 13.1절의 E-04·E-17·E-19.

## 1. 누가 누구에게 묻는가

```
작업 관리 (D) ──ExecuteLocalTask(execution_id, assignment_generation)──▶ 실행기 (A)
     ▲  /fleet/assignment_check (CheckAssignment)                    │  ▲
     └───────────────── 물리 동작 전, 조작 중 1초마다 ─────────────────┘  │ executor/lease (ExecutionLease)
                                                                         │ 첫 동작 전 FIRST, 0.5초마다 RENEW
     /robot_N/executor/query (QueryExecution) ◀── 응답 유실·재시작 때     │
                                                     조작 서버 (C) ──────┘
                                     executor/lease/revoke (ExecutionLeaseRevoke) ◀── A가 철회
```

| 인터페이스 | 방향 | 하는 일 |
|---|---|---|
| `srv/CheckAssignment` | A → D | 이 실행이 아직 유효한 배정인가. D는 실행 원장에서 그 실행이 열려 있고(SENT·ACCEPTED) 로봇·배정 세대가 맞고 작업이 닫히지 않았을 때만 유효로 답한다. 전체 정지 중이면 무효. 유효 기간 `validity_s`(기본 3초)와 D의 세션 ID를 함께 돌려준다 |
| `srv/ExecutionLease` | C → A | 조작 lease를 받는다(`KIND_FIRST`) / 늘린다(`KIND_RENEW`). 실행 ID와 goal UUID에 묶인다. 길이는 `min(상한 2초, A의 남은 권한)` |
| `msg/ExecutionLeaseRevoke` | A → C | lease 철회. 실행 ID·goal·lease 세대가 맞을 때만 C가 받는다 |
| `srv/QueryExecution` | D → A | 실행 ID로 실제 결과를 묻는다(상태, 오류 코드, 조작 결과, 집게·적재 상태) |

Action 필드: `ExecuteLocalTask` goal에 `assignment_generation`, 결과 코드 `ERROR_ASSIGNMENT_INVALID`(12)·`ERROR_DUPLICATE_REQUEST`(13)·`ERROR_UNCERTAIN`(14). `ManipulateObject` goal에 `execution_id`, 결과 코드 `ERROR_LEASE`(8)·`ERROR_DUPLICATE_REQUEST`(9).

## 2. 실행기(A)

- **원장.** 받은 실행 ID를 실행 전에 `log/executor_<로봇>_ledger.json`에 `ACCEPTED`로 남기고, 끝나면 결과와 인자 요약을 적는다(임시 파일 + fsync + 이름 바꾸기). 다시 뜰 때 끝나지 않은 기록은 `UNCERTAIN`으로 바꾼다. 읽을 수 없으면 뜨지 않는다.
- **중복 요청.** 같은 ID가 다시 오면: 인자가 다르면 `ERROR_DUPLICATE_REQUEST`, 아직 실행 중이면 같은 오류, 끝났으면 다시 실행하지 않고 기록된 결과("[기록된 결과] …")를 돌려준다. 실행 ID가 없으면 거절한다.
- **배정 확인.** 물리 동작 전에 D에 묻는다(1초 기다림). 처음 받은 D 세션 ID를 기억하고, 바뀌면(작업 관리가 다시 떴다) 무효로 본다. 권한은 묻기 시작한 시각 + `validity_s`까지다.
- **lease 발급.** 조작 중인 실행 ID·goal과 맞을 때만 준다. 조작 서버는 goal을 받자마자 lease를 요청하므로 실행기가 수락 응답을 받기 전에 올 수 있다. 그래서 실행기는 goal을 보내기 전에 그 실행을 진행 중으로 두고, 첫 FIRST 요청의 goal UUID를 묶은 뒤 수락 응답의 UUID와 대조한다(다르면 철회하고 취소). 처음에는 수락 응답을 받은 뒤에 진행 중으로 두어, 두 번째 내려놓기가 `NO_ACTIVE_GOAL`로 거절된 적이 있다(2026-12-01 운송 시연, 고친 뒤 재시연 통과). 이미 준 lease를 두고 다시 FIRST가 오면(C가 다시 떴다) `LEASE_RESYNC_UNCERTAIN`으로 거절한다. 철회했거나 기한이 지난 lease는 늘리지 않는다.
- **권한을 잃으면**(무효 응답, 응답 없음으로 기한 경과, 세션 바뀜) lease를 철회하고 조작 goal을 취소한 뒤 `ERROR_ASSIGNMENT_INVALID`로 끝낸다. 취소·인터록으로 끝날 때도 철회한다.

매개변수: `require_assignment`(기본 `true`), `assignment_period`(1.0초), `lease_cap`(2.0초), `ledger`(원장 경로).

시간 유효성이 무효이거나 끊기면 새 조작·잠금 해제를 `ERROR_TIME_INVALID`로 시작하지 않고, 첫 lease를 `TIME_INVALID`로 거절한다. 진행 중 조작의 갱신은 막지 않는다([time.md](time.md)).

## 3. 조작 서버(C)

- 실행 ID가 없으면 goal을 받지 않는다(`require_lease`가 켜져 있을 때). 같은 ID가 실행 중이거나 인자가 다르면 받지 않는다. 끝난 ID면 움직이지 않고 기록된 결과를 돌려준다.
- 첫 물리 동작 전에 lease를 받는다. 못 받으면 `ERROR_LEASE`로 시작하지 않는다.
- 0.5초마다 늘린다. 철회를 받거나 늘리지 못해 기한이 지나면 진행 중인 팔 동작을 멈추고(`move_group` stop), 집게는 그대로 둔다(물건을 놓지 않는다). 단계를 시작하기 전마다 lease를 확인하므로 다음 단계도 시작하지 않는다. 결과는 `ERROR_LEASE`.
- 한 단계 안에서도 팔 실행 요청을 보내기 직전과 재시도마다 lease를 확인한다. 경로를 계산하는 동안 철회가 오면 그 경로를 실행하지 않는다. 확인과 실행 요청 사이의 짧은 틈에 철회가 올 수도 있어서, lease를 잃은 뒤에는 goal이 끝날 때까지 0.5초마다 다시 멈춘다(2026-12-02. 전에는 철회로 멈춘 동작을 실행 실패로 보고 다시 실행했고, 계산 중에 온 철회는 놓쳤다).
- lease 때문에 보유 확인 단계 앞에서 멈추면, 보유 여부를 집게 감지 센서로만 정하고 집게를 열지 않는다(전에는 집기 전 값 "없음"이 남아 헛집기로 보고 집게를 열었다).
- 끝난 결과는 메모리에만 둔다(최근 2000건). 조작 서버가 다시 뜨면 잊으므로, 그 뒤의 같은 ID는 A의 원장이 막는다.

매개변수: `require_lease`(기본 `true`), `lease_renew_period`(0.5초).

## 4. 작업 관리(D)

- 로컬 작업 goal에 배정 세대를 넣는다. 단계 키에 인계 번호와 자리 번호를 넣어, 서로 다른 인계의 같은 동작이 같은 실행 ID가 되지 않게 했다.
- **응답 유실(E-04).** 수락 응답이 시간 안에 오지 않으면 같은 실행 ID로 실행기에 묻고, 끝날 때까지 조회로 결과를 기다린다(`exec_recovered`). 실행기가 그 ID를 모르면(요청이 닿지 않았다) 같은 ID로 한 번만 다시 보낸다(`exec_resend`). 결과 응답이 늦을 때도 먼저 묻는다.
- `ERROR_ASSIGNMENT_INVALID`·`ERROR_UNCERTAIN`은 인터록처럼 다룬다(재시도하지 않고 팀을 세운다).
- **재시작.** 결과를 모르는 조작 실행을 실행기에 물어 그 답을 원장에 남긴다(`restore` / `queried`). 지금은 답과 상관없이 일하던 팀은 격리한다([ledger.md](ledger.md) 3절).

## 5. 시험용 스위치

시작할 때만 읽는다(실행 중 매개변수 변경은 거절된다).

| 변수 | 내용 | 기본 |
|---|---|---|
| `TS_REQUIRE_ASSIGNMENT` | `false`면 실행기가 배정 확인과 실행 ID를 요구하지 않는다. 작업 관리 없이 실행기를 직접 부르는 `demo_executor.sh`·`demo_lease_revoke.sh`만 끈다 | `true` |
| `TS_REQUIRE_LEASE` | `false`면 조작 서버가 lease와 실행 ID를 요구하지 않는다. 조작 서버를 직접 부르는 `demo_pick.sh`·`demo_unload.sh`·`demo_grasp_collect.sh`·`demo_dock.sh`·`demo_executor.sh`가 끈다 | `true` |
| `TS_INJECT_LOST_RESPONSES` | N을 주면 `demo_ops.sh`의 작업 관리가 처음 N번의 로컬 작업 수락 응답을 잃은 것으로 친다(E-04 시험) | `0` |

## 6. 시뮬레이션에서 확인한 것 (2026-11-30)

| 시험 | 결과 |
|---|---|
| 정상 운송(로봇별 Agent 포함, 상자 2개) | 통과. 작업 관리가 보낸 조작 8건 = 조작 서버가 시작한 goal 8건 |
| 수락 응답 3건 유실(E-04) | 통과. 3건 모두 조회로 결과를 되찾았고 다시 보낸 것 0건. 조작 8건 = 8건(중복 없음) |
| 바깥 프로세스가 실행기에 팔 접기 요청 | 거절(`ERROR_ASSIGNMENT_INVALID`, D가 `EXECUTION_UNKNOWN`). 같은 ID 다시: 기록된 결과만(E-17). 같은 ID 다른 인자: `ERROR_DUPLICATE_REQUEST`. ID 없음: 거절 |
| 바깥 프로세스가 조작 서버 직접 호출 | ID 있음: lease 거절(`NO_ACTIVE_GOAL`)로 시작하지 않음. ID 없음: goal 자체를 받지 않음 |
| 목적지에서 집는 도중 작업 관리를 죽임(E-19) | 3.0초 뒤 실행기가 권한을 잃고 lease 철회, 같은 순간 조작 서버가 팔 동작을 멈춤(집게 그대로). 3.8초 뒤 다음 단계(운반 자세로 이동) 앞에서 실패로 끝남 |
| 작업 관리를 다시 띄움 | 결과를 모르던 실행을 실행기에 물어 "FAILED, 조작을 중단시켰다"를 기록. 실은 물품·인계 잠금 때문에 팀은 격리 |
| 상자를 들어 올리는 도중 철회(`demo_lease_revoke.sh`, 2026-12-02) | LIFT가 시작되면 상대 로봇의 인계 잠금을 바깥에서 풀어 실행기가 철회하게 한다. 판정 5가지: 실행기의 중단, 조작 서버의 철회 수신, 철회 뒤 팔 실행 요청 0건, 철회 1초 뒤부터 팔 관절 이동 0.01 rad 미만, 집게가 벌어지지 않음. 지금 코드 5/5 통과(손목 0.0002 rad, 집게 0.211 유지). 수정 전 코드(f7a39df)는 2/5: 철회 뒤 실행 요청 1건, 손목 0.30 rad, 집게를 완전히 열었다 |

## 7. 설계와 다른 점, 남은 것

- **명령별 lease 확인(`CheckCommandLease`)은 넣지 않았다.** 계약은 팔·집게 제어기가 명령마다 lease를 확인하게 하지만, 이 프로젝트는 조작 서버가 MoveIt과 집게 Action을 직접 부른다. 대신 조작 서버가 단계마다 스스로 확인하고, lease를 잃으면 진행 중인 궤적을 멈춘다. 그래서 조작 서버를 거치지 않고 팔·집게 제어기 Action을 직접 부르는 것은 막지 못한다(보안 2단계, [auth-design.md](auth-design.md) 9.7절).
- 권한을 잃은 뒤 팔이 멈추기까지 최대 `validity_s`(3초)가 걸린다. 줄이려면 유효 기간과 확인 주기를 함께 줄인다.
- 서비스 호출에 발신자 인증이 없다. 실행 ID와 goal UUID를 아는 프로세스는 lease를 받을 수 있다(조작 중인 goal과 맞아야 하므로 새 동작을 시작시키지는 못한다).
- 주행(Nav2)·정차(DockAtPose)는 실행 ID로 중복을 막지 않는다. 작업 관리가 직접 부르고 결과 조회 서비스도 없다.
- 조회로 알게 된 결과로 재시작 뒤 일을 이어 가지는 않는다(기록만 한다).
