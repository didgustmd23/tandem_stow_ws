# 발신자 인증 1단계: Agent 평면 SROS2와 ASSISTED 관문 (설계 5.1·7.6절, 계약 D-18, E-23·E-26)

[auth-design.md](auth-design.md)의 1단계(5~7절)를 구현했다. 작업 관리·Agent·관제 중계만 SROS2로 띄우고, Agent 토픽(계획·제안·추론 상태·snapshot)만 보호한다(혼합 구성). 로봇 제어 경로(구동 잠금, 속도 명령, 조작 Action 등)는 2단계에서 보호한다([control-auth.md](control-auth.md)). `TS_SECURITY=1`은 두 단계를 함께 켠다.

## 1. 구성

| 파일 | 하는 일 |
|---|---|
| `config/security/governance.xml` | 거버넌스 원본. 인증되지 않은 참여자 허용, 인증된 참여자는 권한 검사. 보호 토픽 `rt/fleet/agent/*`, `rt/*/agent/snapshot`(읽기·쓰기 접근 제어, 메타데이터 서명, 데이터 암호화). 나머지는 보호하지 않는다 |
| `config/security/permissions.yaml` | enclave별 권한 표(아래). 유효 기간 365일 |
| `scripts/security_render.py` | 원본으로 거버넌스·권한 XML을 만들고, 원본 거버넌스의 지문(SHA-256)을 계산한다 |
| `scripts/security_setup.sh` | 키 저장소(기본 `~/.ros/tandem_stow_keystore`, 작업공간 밖) → enclave → 거버넌스·권한을 권한 CA로 서명(`openssl smime`) → `chmod -R go-rwx` → 지문 기록. `--renew`면 새로 만든다 |
| `scripts/env.sh` | `TS_SECURITY=1`이면 `TS_SEC_ENV`(보안 환경 변수 접두어)를 만든다. 셸 전체에는 주지 않는다 |
| `scripts/demo_ops.sh`, `config/supervision.yaml` | 작업 관리·중앙 Agent·로봇별 Agent·관제 중계를 `${TS_SEC_ENV}`와 `--enclave /tandem_stow/<이름>`으로 띄운다(보안을 끄면 접두어가 비고 enclave 인자는 쓰이지 않는다) |
| `ts_operations/auth_state.py` | 작업 관리의 인증 상태 판정과 ASSISTED 관문 |
| `scripts/check_auth.py`, `scripts/auth_probe.py` | 인증 점검(3절). 통과하면 `log/auth_check.json`에 지문을 남긴다 |

| enclave | 쓰기 | 읽기 |
|---|---|---|
| `task_manager` | snapshot(전체·로봇별), decision, receive_state | `rt/fleet/agent/*` |
| `agent_central` | `rt/fleet/agent/agent_central/*` | 전체 snapshot, decision, receive_state |
| `agent_robot_1`·`agent_robot_2` | `rt/fleet/agent/agent_robot_N/*` | 자기 로봇 snapshot, decision, receive_state |
| `dashboard` | 없음 | Agent 추론 상태, receive_state |
| `check_injector` | 모든 Agent 토픽 | 모든 Agent 토픽(시험 전용) |

```bash
bash scripts/security_setup.sh                      # 한 번(도메인을 바꾸면 --renew)
source scripts/env.sh && python3 scripts/check_auth.py   # 인증 점검(약 3분) → log/auth_check.json
TS_SECURITY=1 TS_AGENT_MODE=ASSISTED bash scripts/demo_ops.sh --headless 2
```

## 2. 인증 상태와 ASSISTED

작업 관리가 시작할 때 정하고 기록한다(`auth_state`).

| 상태 | 조건 |
|---|---|
| `ENFORCED` | 자기 프로세스가 `ROS_SECURITY_ENABLE=true`·`Enforce`, enclave `/tandem_stow/task_manager`, 키 저장소의 거버넌스가 저장소 원본과 같다(지문), 키 저장소·비밀 키·자기 enclave를 다른 사용자가 읽을 수 없다 |
| `VERIFIED` | `ENFORCED` + 같은 지문으로 인증 점검을 통과한 기록(`log/auth_check.json`) |
| `NONE` | 그 밖 |

- ASSISTED는 `VERIFIED`일 때만 받는다. 아니면 ADVISORY로 낮춰 뜨고 `agent_mode_downgrade`(사유)를 남긴다.
- ASSISTED에서 실행에 반영하는 것은 둘이다.
  - 조작 로봇 Agent의 **집기 후보 선호**: 검증을 통과하면 결정이 `ACCEPTED`이고 다음 집기 Goal에 실린다(조작 서버가 다시 확인하고 최종 선택한다, 설계 7.13절).
  - 로봇별 Agent의 **보류 요청과 재검토 요청**(E-24-A): 보류 요청은 실제 팀 보류가 되고, 재검토 요청은 자기 자리가 건 보류만 받는다. 푸는 판정은 작업 관리가 한다([holds.md](holds.md) 3절).
- 중앙 계획은 ASSISTED에서도 기록만 한다(작업 관리의 실행이 계획 형식이 아니다).
- 발신자 확인은 "그 토픽에 쓸 권한이 그 enclave에만 있다"로 한다. DDS는 받은 메시지를 쓴 쪽의 인증서를 응용에 알려 주지 않는다. 그 위에 지금의 필드 대조(경로의 Agent = `sender_agent_id`, 세션, 세대, 대상, 허용 행동)를 그대로 한다.
- 시뮬레이션 시험용 모드(`TS_SIM_APPLY_CANDIDATES`, 인증 없음)는 그대로 둔다(ADVISORY에서만). ASSISTED가 같은 반영을 인증 아래에서 한다.

## 3. 점검 (2026-12-02)

`scripts/check_auth.py`, 시뮬레이션 없이, 11가지 모두 통과.

| 경우 | 결과 |
|---|---|
| 준비 | 보안 작업 관리 `ENFORCED`, 주입기가 수신 상태·snapshot을 받음 |
| A 조작 로봇 Agent 자격으로 제 경로에 제안 | 작업 관리가 받아 결정(낡은 snapshot이라 `STALE_SNAPSHOT`, 도착이 확인됨) |
| B 보안을 켜지 않은 프로세스가 같은 경로에 제안 | 결정·기록 0건 |
| C 운송 로봇 Agent 자격으로 조작 로봇 경로에 제안 | 발행자를 만들지 못함, 결정 0건 |
| D 보안을 켜지 않은 프로세스가 로봇 snapshot 엿듣기 | 0건(주입기는 10건) |
| E 신뢰 주입기가 `sender_agent_id`를 바꿔 제안 | `AUTH_FAILED SENDER:agent_robot_2`(필드 대조가 살아 있다) |
| F1 다른 키로 서명한 권한 | 노드가 뜨지 못함 |
| F2 기간이 지난 권한 | 노드가 뜨지 못함 |
| G1 보안을 끈 작업 관리의 ASSISTED 요청 | `NONE`, ADVISORY로 낮춤 |
| G2 점검 기록이 없는 보안 작업 관리의 ASSISTED 요청 | `ENFORCED`, ADVISORY로 낮춤 |
| H 점검 통과 뒤 ASSISTED 요청 | `VERIFIED`, ASSISTED로 뜸(2단계 뒤로는 제어 평면 점검 기록도 필요하다. 이 점검은 그 조건을 끄고 Agent 평면만 본다) |

회귀: 아래 표(4절)에 이어 적는다.

## 4. 회귀

| 시험 | 결과 |
|---|---|
| Agent 통합 점검 21가지, 보안 끔 | 21/21 통과 |
| Agent 통합 점검 21가지, 보안 켬(`TS_SECURITY=1`) | 21/21 통과 |
| 보안 ASSISTED 운송 시연(로봇 2대, 상자 2개) | 종합 통과. `auth_state` `VERIFIED`, `agent_mode` `ASSISTED`, 후보 선호 제안 2건 `ACCEPTED`, 두 집기 모두 `candidate_preference` 반영(`applied: true`), 두 상자 제자리(수평 0.016·0.017 m) |
| 단위 시험(`ts_operations`·`ts_supervisor`) | 모두 통과 |

## 5. 설계와 다른 점, 한계

- **로봇 제어 경로는 이 단계의 보호 밖이었다.** 2단계([control-auth.md](control-auth.md))에서 구동 잠금 서비스, 속도 명령, 조작·정차 Action, 팔·집게 제어기, 운영자 요청을 보호 이름에 넣었다. 작업 관리의 `VERIFIED`에는 두 점검 기록(`log/auth_check.json`, `log/control_auth_check.json`)이 모두 필요하다.
- 거버넌스가 인증되지 않은 참여자를 받아들인다(혼합 구성). 디스커버리 자체는 보호하지 않는다.
- ASSISTED의 반영 범위는 후보 선호뿐이다. 운영 중 상향 요청(D-18)은 받지 않는다(시작할 때만 정한다).
- 인증서(신원)의 유효 기간은 `ros2 security` 기본(10년)이고 권한만 365일이다. 폐기 목록(CRL)은 만들지 않았다.
- 키 저장소와 CA 비밀 키가 같은 사용자 계정 아래에 있다. 실환경에서는 CA 키를 다른 곳에 두고 로봇에는 enclave만 배포한다.
- 권한은 도메인 번호(77)에 묶인다. 여러 기계·시계 동기는 시뮬레이션에서 확인할 수 없다.
- 키를 훔친 프로세스는 그 Agent로 보인다.
