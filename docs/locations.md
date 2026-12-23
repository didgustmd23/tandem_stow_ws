# 등록 지점과 지도 버전 (설계 7.12절, E-32)

작업 관리는 입고 지점·선반·자리를 **지점 ID**로 다룹니다. 계획·제안·작업은 지점 ID와 그 revision만 주고받고, 좌표는 작업 관리가 배치 파일에서 찾아 씁니다. Agent(LLM)는 좌표를 보지도 내지도 않습니다.

## 1. 지점과 revision

| 종류 | 예 | 좌표에 들어가는 값(배치 파일) |
|---|---|---|
| 입고 지점(STATION) | `IB-01` | 정차 자세(`source_park`), 정차 기준선(`dock_edge`·`dock_y`), 작업대 집기 높이(`pick_x`·`table_top_z`) |
| 선반(RACK) | `rack_A-03` | 선반 위치(`rack_x`·`slots.<선반>.y`), 선반 높이, 팀별 정차 자세(`dest`) |
| 자리(SLOT) | `rack_A-03/L2/0` | 선반 위치와 자리 번호 |

- 지점 ID는 의미가 같으면 지도·배치가 바뀌어도 그대로 둡니다.
- 좌표가 1 mm 넘게 바뀌면 그 지점의 revision이 하나 오릅니다(`MOVED`). 선반을 옮기면 그 선반의 자리도 함께 오릅니다.
- 쓰지 않게 된 지점은 지우지 않고 배치 파일의 `inactive_locations`에 넣습니다(`DEACTIVATED`). 다시 빼면 `ACTIVATED`입니다. 선반을 넣으면 그 선반의 자리도 모두 비활성입니다.
- revision은 작업 관리의 상태 파일에 남아 재시작해도 이어집니다.

## 2. 바꾸는 법

1. 배치 파일(`worlds/<world>.layout.yaml`)을 고칩니다. 좌표를 고치거나 `inactive_locations`에 ID를 넣습니다.
2. 다시 읽기를 요청합니다(보안을 켰으면 앞에 `bash scripts/op.sh`).

   ```bash
   ros2 service call /fleet/layout/reload ts_interfaces/srv/ReloadLayout "{request_id: op-4, reason: 선반 점검}"
   ```

3. 응답의 `changed_locations`에 바뀐 지점이 `<ID>:<변경>:r<revision>`으로 나옵니다. 기록에는 `layout_reload`로 남습니다. 관제 화면의 재고 탭은 5초 안에 비활성 자리를 "비활성"으로 보여 줍니다.

다음 변경은 받지 않고, 하나라도 있으면 아무것도 바꾸지 않습니다.

- 지점 ID 삭제: 예약·재고·기록이 그 ID를 가리킬 수 있습니다. `inactive_locations`에 넣습니다.
- 팀 구성(팀, 입고 지점, 자리 로봇): Fleet 설정이 정합니다.
- 통로 변경: 통로 상태와 허가가 통로 형상을 전제로 합니다. 작업 관리를 다시 띄워 바꿉니다.
- `inactive_locations`에 있는 모르는 ID.

## 3. 진행 중인 작업

다시 읽기는 진행 중인 동작을 끊지 않습니다. 각 팀이 다음 단계 앞에서 새 값으로 다시 확인합니다.

| 상황 | 작업 관리가 하는 일 |
|---|---|
| 실은 물품의 목적지 자리가 비활성 | 같은 선반의 다른 빈 자리로 예약을 옮깁니다. 모자라면 같은 팀의 다른 선반으로 모두 옮깁니다(한 선반에 내립니다). 기록 `reservation_moved` |
| 이미 선반 앞에 섰다 | 그 선반 안에서만 옮깁니다 |
| 옮길 자리가 없음, 입고 지점이 비활성 | 팀 보류 `LOCATION_INACTIVE`. 유효한 자리나 입고 지점이 생기면 재판정에서 풀립니다. 30분(`location_hold_limit`)이 지나면 실패 종료합니다 |
| 목적지 선반·입고 지점의 좌표가 바뀜 | 다음 주행은 새 정차 자세로 갑니다 |
| 비활성 자리에 이미 놓인 재고 | 그대로 둡니다(응답에 알려 줍니다) |

## 4. 지도 버전

지도 파일 옆의 정보 파일(`maps/<이름>.info.yaml`)에 채택한 지도 revision과 그림 파일의 SHA-256이 있습니다. 배치 파일의 `surveyed_maps`는 지점 좌표를 어느 지도의 몇 번째 revision에서 확인했는지 적습니다.

```bash
python3 scripts/map_info.py maps/tandem_warehouse_slam.yaml           # 지금 상태(아무것도 쓰지 않는다)
python3 scripts/map_info.py maps/tandem_warehouse_slam.yaml --adopt   # 그림이 바뀌었으면 revision을 올려 채택한다
```

작업 관리는 `-p map:=<지도 yaml>`로 받은 지도에 대해 다음을 확인합니다. 하나라도 맞지 않으면 팀 보류 `MAP_MISMATCH`로 새 단계를 막습니다.

- 정보 파일을 읽을 수 있는가.
- 그림의 해시가 채택한 것과 같은가.
- `surveyed_maps`의 revision이 지금 지도와 같은가.

새 지도를 채택했으면 지점 좌표를 다시 확인하고, `surveyed_maps`를 고친 뒤 다시 읽기를 부릅니다. 지도를 지정하지 않은 실행(시험 하네스)은 확인하지 않습니다(revision 0).

## 5. Agent 계획·제안의 검증

snapshot에는 지도 revision, `map_ok`, 그 팀의 지점 목록(`locations`: ID, 종류, revision, 유효 여부)이 들어 있습니다. 비활성 빈 자리는 `SlotState.STATE_INACTIVE`입니다. 어댑터가 계획의 단계마다, 그리고 제안에 지점 revision과 지도 revision을 채웁니다.

| 경우 | 거절 사유 | 내용 |
|---|---|---|
| 지도·지점 revision이 지금과 다름 | `STALE_SNAPSHOT` | `MAP_REVISION:a!=b`, `LOCATION_REVISION:<ID>:a!=b` |
| 모르는 지점, 다른 팀 지점 | `TARGET_OUT_OF_SCOPE` | `UNKNOWN_LOCATION:<ID>` |
| 비활성 지점, 지도 불일치 | `PRECONDITION_FAILED` | `LOCATION_INACTIVE:<ID>`, `MAP_MISMATCH` |
| LLM 답에 좌표(`x`, `y`, `pose`, `goal_pose` 등) | 형식 오류(어댑터) | `COORDINATES_NOT_ALLOWED` |

지점 이동·대기 제안(`MOVE_TO_LOCATION`, `WAIT_AT_LOCATION`)은 위 검증을 거쳐 기록만 합니다(`RECORDED_ONLY`). 실행하지 않습니다. LLM의 지시문과 답 스키마에는 아직 내놓지 않았습니다.

## 6. 확인한 것과 한계

- 단위 시험: 지점 장부·목적지 다시 맞추기·변경 거절·지도 버전(`test_locations.py`), 계획·제안 검증과 좌표 거절.
- 작업 관리만 띄워 확인(시뮬레이터 없이, 2026-12-16):
  - 자리를 비활성으로 하면 r2로 오르고 snapshot에서 `STATE_INACTIVE`가 됩니다.
  - 팀 구성 변경은 거절합니다.
  - 다시 활성으로 하면 r3이 됩니다.
- Isaac 운송 2개(2026-12-16): box_001이 운반을 시작한 직후 목적지 `rack_A-03/L2/0`을 비활성으로 다시 읽자(r2), 도착 전에 같은 선반의 `rack_A-03/L2/2`로 예약을 옮겼고(`reservation_moved`) 두 상자 모두 자리에서 수평 3 cm 안으로 들어갔습니다.
- 옮길 자리가 없을 때의 `LOCATION_INACTIVE` 보류는 단위 시험으로만 확인했습니다.
- 지점 이동·대기 제안은 실행 경로가 없습니다(기록만).
