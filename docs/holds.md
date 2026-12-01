# 보류·실패 종료·격리·알림 (설계 4단계)

설계 [DETAILED_DESIGN.md](../../ax_ws/docs/design/DETAILED_DESIGN.md)의 8절(상태 머신), 9.5절(운영 무인과 실패 종료), 9.6절(보류 수명주기), 13절 TC-08·TC-15를 작업 관리(`ts_operations`)에 넣은 것이다. 판정은 `ts_operations/holds.py`(ROS 없음), 연결은 `task_manager.py`.

## 1. 보류

보류는 "다음 단계 시작 차단"이다. 영향 로봇에게 주행·정차·조작을 새로 시키지 않는다. 진행 중인 주행은 취소해 세우고, 진행 중인 팔 동작은 끊지 않고 끝나기를 기다린다. 보류가 풀리면 막혔던 주행·정차를 같은 목표로 다시 보낸다(시도 횟수로 세지 않는다).

| 상태 | 들어가는 조건 | 다음 |
|---|---|---|
| HOLD_PENDING | 보류를 만들었다 | 팔 동작이 끝나고 영향 로봇의 실제 정지(구동 게이트의 `actuation_state`가 STOPPED)를 확인하면 HELD. 30초 안에 확인하지 못하면 정지 미확인으로 RECHECK(실패로 바로 가지 않는다) |
| HELD | 안전 경계 확인 | 자동 판정 사유는 5초마다, 운영자 보류는 재검토 요청이 올 때 RECHECK |
| RECHECK | 재판정 | 사유 해소 + 재개 조건 → RELEASED. 아니면 예산을 하나 쓰고 HELD. 복구 미지원이거나 예산 소진 → FAILED_ISOLATED |
| RELEASED | 끝 | 이 보류만 끝난다. 다른 보류가 남아 있으면 로봇은 계속 막혀 있다 |
| FAILED_ISOLATED | 끝 | 영향 로봇·입고 지점·물품을 격리하고 작업을 FAILED로 두고 실패 사건을 남긴다 |

재개 조건: 영향 로봇의 실제 정지, 진행 중 조작 없음, 적재가 작업 관리의 기록과 같고 실은 물품이 모두 STOWED, 전체 정지 아님. RELEASED와 FAILED_ISOLATED는 어느 쪽도 구동·인계·통로 잠금을 푸는 명령이 아니다(실패해도 실행 계층의 보호 잠금과 통로 점유는 그대로다).

| 사유 | 누가 만드나 | 복구 |
|---|---|---|
| `LOAD_UNKNOWN` | 운송 중 적재 판정 불가가 3초 넘게 이어짐 | 판정이 STOWED로 돌아오면 풀고 이어 간다. 재판정 6회(약 30초)를 넘기면 실패 |
| `LOAD_LOST` | 운송 중 실은 물품이 사라짐 | 없음 → 실패 |
| `INPUT_UNTRUSTED` | 입력의 상식 검사(`input_guard.py`)가 입력을 믿지 않게 됨 | 없음 → 실패 |
| `RECOVERY_EXHAUSTED` | 팀의 자동 복구가 끝남(재시도 예산 소진, 보유 상태 불명 등) | 없음 → 실패 |
| `STATION_BLOCKED` | 싣지 못한 물체가 작업대에 남음 | 없음 → 입고 지점만 격리(로봇은 막지 않는다) |
| `OPERATOR_HOLD` | 운영자·시험 하네스 | 재검토 요청이 와야 재판정. 30분(`operator_hold_limit`)을 넘기면 실패 |
| `SAFE_STOP` | 전체 정지 요청 | 해제 절차 없음(다시 띄울 때까지 유지) |
| `NODE_RESTART` | 공용 감독기가 맡은 노드가 죽어 재시작을 요청함 | 다시 떠서 준비되면 풀린다. 재시작 실패·예산 소진이면 실패([supervisor.md](supervisor.md)) |
| `ROBOT_FAULT` | 로봇의 실행기·Nav2·구동 게이트가 2초 넘게 응답하지 않음 | 같은 역할의 예비로 바꾸면 풀린다. 바꿀 수 없으면(물품 보유, 통로 안 등) `SUBSTITUTION_REFUSED`로 실패([fleet.md](fleet.md)) |

## 2. 실패 사건과 후속 작업

보류가 실패로 끝나면 사후 검토 알림(`POST_REVIEW_REQUIRED`)을 남긴다: 원인, 보류, 영향 작업·로봇·물품·입고 지점, 점유가 불명확한 통로, 시도·예산, 물체 상태(UNKNOWN·LOST는 그대로), 정지 확인 여부, 막힌 후속 작업, 필요한 사후 조치. 기록 파일(`log/ops_ledger.jsonl`의 `failure_event`)이 기준이고 `/fleet/failures`(사건마다)와 `/fleet/failures/history`(최근 100건)로도 낸다. 사람의 응답은 실패 확정이나 잠금 해제의 조건이 아니다.

후속 작업 승인: 대기 작업을 시작하기 전에 전체 정지 중인지, 그 작업의 입고 지점·물품이 격리됐는지 본다. 걸리면 시작하지 않고 작업에 사유를 붙인다(`follow_up_blocked`). 지금 배치는 팀마다 입고 지점이 하나라, 입고 지점이 격리되면 그 팀이 할 수 있는 독립 작업은 없다.

## 3. 운영자·시험 하네스의 요청

| 서비스 | 하는 일 |
|---|---|
| `/fleet/holds/request` (`RequestHold`) | 팀에 운영자 보류를 건다 |
| `/fleet/holds/resume_review` (`RequestResumeReview`) | 보류의 재검토를 요청한다. 재개 명령이 아니다: 재개 조건이 맞을 때만 풀린다 |
| `/fleet/tasks/cancel` (`CancelTask`) | 대기(QUEUED) 작업만 취소한다. 실행 중인 작업은 물체 위치를 확정할 수 없어 거절한다(보류로 멈춘다) |
| `/fleet/safe_stop/request` (`RequestSafeStop`) | 전체 정지: 모든 로봇을 막고 구동 게이트에 `safe_stop` 잠금을 건다. 수락은 정지 완료가 아니다. 이 서비스로 풀지 않는다 |

상태 토픽: `/fleet/holds`(보류 목록), `/fleet/mode`(Agent 모드와 시스템 상태 NORMAL/SAFE_STOP).

`RequestHold`·`RequestResumeReview`·`CancelTask`는 설계 계약에 없는 이름이다. 계약의 Agent `REQUEST_HOLD`·`REQUEST_RESUME_REVIEW`가 ASSISTED에서 할 일을 시험하려고 두었다. Agent의 보류 요청은 지금도 ADVISORY라 기록만 한다.

## 4. 시뮬레이션에서 확인한 것 (2026-11-29)

| 시험 | 결과 |
|---|---|
| 운송 중 적재 이탈(`demo_recovery.sh load-lost`) | 통과. 보류 → 정지 확인 → 실패 사건 1건(원인 RECOVERY_UNSUPPORTED, 작업 둘, 물체 상태 "box_001 LOST, box_002 STOWED", 정지 확인) |
| 복구 소진(`demo_recovery.sh exhaust`) | 통과. 첫 상자는 배달하고 입고 지점 IB-01을 격리하는 실패 사건 1건 |
| 운영자 보류 → 재검토 → 재개(TC-08) | 운송 중 보류를 걸자 robot_2가 그 자리에 섰다(4초 동안 위치 그대로). 실행 중 작업 취소는 거절. 재검토 요청 뒤 RELEASED, 주행을 다시 보내 두 상자 모두 선반에 놓았다 |
| 전체 정지 | 로봇이 섰고 두 구동 게이트에 `safe_stop` 잠금, `/fleet/mode`는 SAFE_STOP. 재검토 요청에도 유지, 40초 뒤에도 팀이 실패 처리되지 않았다 |

처음 돌렸을 때 찾아 고친 것: 보류로 세우는 사이에 정차가 '취소' 대신 '실패'로 끝나면 팀을 실패 처리했다(이제 보류 중의 실패는 세지 않고 기다린다). 디스커버리 직후 노드 이름이 아직 없는 발행자(`_NODE_NAME_UNKNOWN_`)를 낯선 발행자로 잡았다(이제 5초 넘게 남을 때만). 실패 종료 때 rclpy 로그 호출 오류로 실패 사건을 남기지 못했다.

## 5. 아직 없는 것

- 전체 정지 해제, 격리의 사후 해제(실제 상태 대조 후 재등록) 절차. 지금은 다시 띄워야 한다.
- 보류·격리·실패 사건의 재시작 후 복원(설계 5단계의 영속 복원). 기록 파일에는 남지만 다시 읽지 않는다.
- 실행 계층(A)·조작(C)·위치(B)가 내는 실패 사건(`failures/report`)과 조건 재확인 서비스(`RecheckCondition`). 지금은 작업 관리가 자기 관측으로만 판정한다.
- 인계 중 정차 보정·재관측 이동 절차(9.7절), 보류 중 운송 로봇을 안전 대기 지점으로 보내는 것(지금은 그 자리에 세운다).
- 이 서비스들의 호출자 제한. 같은 도메인의 누구나 부를 수 있다(보안 2단계, [auth-design.md](auth-design.md)).
