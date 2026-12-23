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
| `BATTERY_LOW`, `LOAD_UNCONFIRMED`, `GRASP_UNLIKELY` (출처 `AGENT`) | ASSISTED에서 로봇별 Agent의 보류 요청(E-24-A, 아래) | 재검토 요청이 와야 재판정. 120초(`agent_hold_limit`)가 지나면 요청이 없어도 한 번 재판정해 사유가 풀렸으면 풀고, 아니면 실패 |
| `SAFE_STOP` | 전체 정지 요청 | 자동으로는 풀지 않는다. 운영자 사후 조치로만 해제(5절) |
| `NODE_RESTART` | 공용 감독기가 맡은 노드가 죽어 재시작을 요청함 | 다시 떠서 준비되면 풀린다. 재시작 실패·예산 소진이면 실패([supervisor.md](supervisor.md)) |
| `TIME_INVALID` | 시간 유효성(`/fleet/time_validity`)이 VALID가 아니거나 3초 넘게 끊김(sim time 정지·역행·RTF 이탈) | 다시 유효해지고 구동 상태·적재 판정을 새로 받으면 풀린다. 600초를 넘기면 실패([time.md](time.md)) |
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
| `/fleet/post_action/release` (`PostActionRelease`) | 운영자 사후 조치: 실패 사건의 격리, 막힌 통로, 전체 정지, 고장 로봇을 하나씩 푼다(5절) |

상태 토픽: `/fleet/holds`(보류 목록), `/fleet/mode`(Agent 모드와 시스템 상태 NORMAL/SAFE_STOP).

`RequestHold`·`RequestResumeReview`·`CancelTask`는 설계 계약에 없는 이름이다. 계약의 Agent `REQUEST_HOLD`·`REQUEST_RESUME_REVIEW`가 할 일을 운영자 쪽에서도 시험하려고 두었다.

### Agent의 보류와 재검토 (ASSISTED, 설계 E-24-A)

ADVISORY에서 Agent의 보류 요청은 기록만 한다. ASSISTED(발신자 인증 `VERIFIED`)에서는 검증과 예산을 통과한 요청이 실제 팀 보류가 된다.

- **보류.** 사유는 Agent가 낸 사유 코드 그대로, 출처는 `AGENT`. 팀의 두 로봇을 막는다. 같은 팀·같은 사유의 보류가 이미 진행 중이면 그것에 합친다(`SAME_AS:<hold_id>`). 보류에는 건 Agent·로봇·자리(`team_1/transport` 등)·제안 ID가 남는다.
- **보이는 범위.** 로봇별 snapshot의 `holds`에 그 자리가 건 진행 중 보류만 실린다.
- **재검토 요청(`REQUEST_RESUME_REVIEW`).** 근거로 보류 하나(`hold:<hold_id>`)를 든다. 같은 자리가 건 보류만 받는다. 남의 보류면 `PRECONDITION_FAILED` `NOT_OWN_HOLD`로 거절한다(위반으로 세지 않는다). 받은 요청은 재개 명령이 아니다: 작업 관리가 자기 상태로 사유를 다시 판정하고 재개 조건까지 맞아야 푼다(설계 E-09).
- **사유 해소 판정.** `BATTERY_LOW`는 그 로봇이 저전력이 아닐 때, `LOAD_UNCONFIRMED`는 적재 판정이 작업과 맞을 때, `GRASP_UNLIKELY`는 새 후보 묶음의 가장 좋은 성공 확률이 0.30 이상일 때.
- **건 Agent가 사라지면.** 120초(`agent_hold_limit`)가 지나면 요청 없이도 한 번 재판정한다. 풀렸으면 풀고, 아니면 `RECHECK_BUDGET_EXHAUSTED`로 실패 종료한다. 운영 연속성 때문에 바로 실패로 격리하지 않고 한 번 더 본다.
- **예산.** 같은 자리가 같은 작업·사유로 다시 보내면 진행 중 보류로 합친다. 그 보류가 이미 끝났으면 `BUDGET_EXHAUSTED` `HOLD_ENDED`로 거절한다. 다시 막아야 하면 운영자 보류를 쓴다.

단위 시험으로 확인했다. 가제보 저전력 시연(ASSISTED, 인증 `VERIFIED`)에서 보류 → HELD → 재검토 → RELEASED를 1회 확인했다(2026-12-16). 120초 시한과 남의 보류 거절은 단위 시험만 했다.

## 4. 시뮬레이션에서 확인한 것 (2026-11-29)

| 시험 | 결과 |
|---|---|
| 운송 중 적재 이탈(`demo_recovery.sh load-lost`) | 통과. 보류 → 정지 확인 → 실패 사건 1건(원인 RECOVERY_UNSUPPORTED, 작업 둘, 물체 상태 "box_001 LOST, box_002 STOWED", 정지 확인) |
| 복구 소진(`demo_recovery.sh exhaust`) | 통과. 첫 상자는 배달하고 입고 지점 IB-01을 격리하는 실패 사건 1건 |
| 운영자 보류 → 재검토 → 재개(TC-08) | 운송 중 보류를 걸자 robot_2가 그 자리에 섰다(4초 동안 위치 그대로). 실행 중 작업 취소는 거절. 재검토 요청 뒤 RELEASED, 주행을 다시 보내 두 상자 모두 선반에 놓았다 |
| 전체 정지 | 로봇이 섰고 두 구동 게이트에 `safe_stop` 잠금, `/fleet/mode`는 SAFE_STOP. 재검토 요청에도 유지, 40초 뒤에도 팀이 실패 처리되지 않았다 |

처음 돌렸을 때 찾아 고친 것: 보류로 세우는 사이에 정차가 '취소' 대신 '실패'로 끝나면 팀을 실패 처리했다(이제 보류 중의 실패는 세지 않고 기다린다). 디스커버리 직후 노드 이름이 아직 없는 발행자(`_NODE_NAME_UNKNOWN_`)를 낯선 발행자로 잡았다(이제 5초 넘게 남을 때만). 실패 종료 때 rclpy 로그 호출 오류로 실패 사건을 남기지 못했다.

## 5. 사후 조치 (설계 9.5·9.6·9.10·14절, 계약의 ReleaseCorridor·ClearFault)

실패로 끝난 격리, 막힌 통로, 전체 정지, 고장 로봇은 자동으로 풀지 않는다. 사람이 현장을 확인하고 대상과 사유를 적어 요청하면, 작업 관리가 실제 상태를 대조해 조건이 맞는 것만 푼다. 판정은 `ts_operations/post_action.py`(ROS 없음), 연결은 `task_manager.py`의 `on_post_action`.

원칙:
- 운영자 요청이 있어야만 푼다. 시간 경과, 알림 응답, Agent(LLM) 요청으로는 풀지 않는다. 사유가 비면 거절한다.
- 대상 하나씩 푼다. 조건이 맞지 않는 것은 남기고, 무엇이 막는지(`blockers`)를 돌려준다. 일부만 풀 수도 있다.
- 다 쓴 복구 예산은 다시 주지 않는다. 실패한 작업은 FAILED 그대로고, 다시 운반하려면 새 입고(새 회차)로 받는다.
- 그 대상 때문에 걸린 구동 잠금만 푼다. 전체 정지(`safe_stop`)와 고장(`fault`) 잠금은 각자의 해제 경로로만 푼다.
- 관제 화면의 중계는 쓰기 서비스를 열지 않는다. 사후 조치는 작업 관리와 같은 도메인의 명령줄 도구로만 한다.

| 대상 | 푸는 조건(실제 상태) | 풀리면 |
|---|---|---|
| 실패 사건(`failure`) | 로봇마다: 실제 정지, 실행기 응답, 위치 추정 있음, 통로 밖, 운송은 적재함이 비어 있음(적재 판정 있음), 조작은 집게가 비어 있음(보유 판정 있음). 물체마다: 적재 기록에 없음. 입고 지점: 작업대 점유 센서가 false(값이 없거나 2초보다 오래되면 남긴다) | 그 로봇·물체·입고 지점의 격리를 푼다. 로봇의 `protection:load`·`restart`·`handover` 잠금을 푼다. 팀 로봇이 모두 풀리면 운송 루프를 다시 띄운다(`team_restart`, 새 입고만) |
| 막힌 통로(`corridor`) | 통로가 BLOCKED_UNKNOWN이고 모든 로봇이 통로 밖(위치를 모르는 로봇이 있으면 남긴다). 장애물이 치워졌는지는 관측하지 않는다(운영자 사유로 기록) | FREE |
| 전체 정지(`safe-stop`) | 운영 중인 팀의 모든 로봇이 실제로 정지 | 새 작업 승인 가능. 구동 게이트의 `safe_stop` 잠금을 푼다. 전체 정지 보류에는 재검토 요청을 붙인다(다른 잠금·보류는 그대로) |
| 고장 로봇(`robot`) | 로봇 조건(실패 사건과 같다) + 건전성 정상(실행기·Nav2·구동 게이트 응답) | FAULT → AVAILABLE(예비). `fault` 잠금을 푼다. 배정 세대는 그대로고 원래 자리로 돌아가지 않는다(다음 재배정 때 예비로 쓰인다) |

명령줄 도구(`scripts/post_action.py`, 종료 코드: 하나라도 풀었으면 0):

```bash
python3 scripts/post_action.py list                                  # 풀 수 있는 대상
python3 scripts/post_action.py failure fail-0001 "작업대 비움 확인"
python3 scripts/post_action.py corridor C-01 "장애물 치움 확인"
python3 scripts/post_action.py safe-stop "현장 확인"
python3 scripts/post_action.py robot robot_2 "실행기 다시 띄움 확인"
```

기록: 요청마다 `log/ops_ledger.jsonl`에 `post_action`(요청 ID, 종류, 대상, 사유, 수락, 푼 것, 남긴 것)을 남긴다. 실패 사건이면 그 사건의 `post_action` 칸에 "사후 조치(요청 ID): … 격리 해제 — 사유"를 덧붙여 `/fleet/failures/history`로 다시 낸다. 함께 남는 것: `team_restart`, `fleet_reinstate`, `safe_stop`(phase release). 관제 화면의 기록 탭은 이 기록을 보여 주고, 보류 탭은 사후 조치를 한 실패 사건을 "사후 조치", 아직 안 한 것을 "사후 검토"로 표시한다.

입고 지점의 작업대 점유: 입고 장치(`scripts/inbound_feeder.py`)가 `/inbound/<지점>/occupied`(`std_msgs/Bool`, 예: `/inbound/ib_01/occupied`)를 1초마다 낸다. 최근 2초 안에 본 상자 위치만 센다. 실제 현장에서는 작업대의 감지 센서가 같은 토픽을 내면 된다.

시뮬레이션 시험(2026-12-02):

| 시험 | 결과 |
|---|---|
| 복구 소진 뒤 입고 지점 해제(`demo_recovery.sh exhaust`) | 입고 장치가 꺼져 센서 값이 없을 때는 IB-01을 남겼다. 장치를 다시 띄워 false가 오자 풀리고 team_1 루프가 다시 떴다. 새 상자 box_011을 새 작업(task-0003)으로 배달(수평 0.015 m). task-0002는 FAILED 그대로 |
| 운송 중 전체 정지 → 해제 | 해제 뒤 운송이 이어져 두 상자 모두 배달. 해제된 뒤의 요청은 "전체 정지 중이 아니다"로 거절. 움직이는 중의 해제 거절은 재현하지 못했다(요청이 닿을 때 이미 서 있었다) |
| 막힌 통로 해제(`demo_recovery.sh retry`) | 막히지 않은 C-02는 거절, BLOCKED_UNKNOWN인 C-01은 FREE |
| 고장 로봇 복귀(3대: robot_1·robot_2·예비 robot_4) | robot_2 실행기를 죽이자 예비 robot_4로 바뀌어 두 상자 배달. 실행기가 죽은 채 요청하면 거절(실행기·적재 판정·건전성). 실행기를 다시 띄운 뒤 AVAILABLE로 돌아오고 구동 잠금이 비었다 |

처음 돌렸을 때 찾아 고친 것: 해제가 성공한 뒤 한 호출 자리에서 로그 단계를 바꿔 작업 관리가 죽었다(rclpy는 같은 자리의 단계 변경을 막는다). 건전성 감시가 고장 로봇에 응답 조회를 보내지 않아 다시 떠도 복귀할 수 없었다. 기록 필드 이름 `kind`가 기록 함수의 인자와 겹쳤다.

## 6. 아직 없는 것

- 물체·입고 지점의 재등록(새 ID 부여·위치 재확인). 지금은 격리만 풀고, 다시 받은 물체는 새 작업이 된다.
- 고장 로봇을 원래 자리로 되돌리는 것(지금은 예비로만 돌아간다).
- 움직이는 중의 전체 정지 해제 거절은 단위 시험으로만 확인했다.
- 보류·격리·실패 사건의 재시작 후 복원(설계 5단계의 영속 복원). 기록 파일에는 남지만 다시 읽지 않는다.
- 실행 계층(A)·조작(C)·위치(B)가 내는 실패 사건(`failures/report`)과 조건 재확인 서비스(`RecheckCondition`). 지금은 작업 관리가 자기 관측으로만 판정한다.
- 물체를 든 채의 인계 중 이동, 목적지에서의 재관측 이동(입고 작업대의 집기 전 재관측 이동은 있다, [reobserve.md](reobserve.md)), 보류 중 운송 로봇을 안전 대기 지점으로 보내는 것(지금은 그 자리에 세운다).
- 이 서비스들의 호출자 제한. 같은 도메인의 누구나 부를 수 있다(보안 2단계, [auth-design.md](auth-design.md)).
