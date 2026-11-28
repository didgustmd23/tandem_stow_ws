# 발신자 인증 구현 방안 (SROS2)

2026-11-28. **설계안이다. 아직 구현하지 않았다.** 3절과 9절의 시험만 이 PC에서 실제로 했다.

**요약.** Agent → 작업 관리의 발신자 인증은 SROS2 혼합 구성(Agent 평면만 보호)으로 된다(3절, 9.1절). 그러나 더 큰 구멍은 그 밖에 있다. 같은 도메인의 아무 프로세스가 구동 잠금을 풀고, 잠금을 건너뛰어 바퀴를 돌리고, 안전 노드의 설정을 바꿀 수 있음을 시뮬레이션에서 확인했다(9.2절). 그래서 **0단계(설정 결함 수정) → 1단계(Agent 평면) → 2단계(제어 평면)** 순서를 권하고, ASSISTED를 여는 조건에 0단계 완료를 넣기를 권한다(9.4절).

## 1. 목적

설계(`~/ax_ws/docs/design/DETAILED_DESIGN.md` 5.1절, 7.6절)와 계약(`INTERFACE_CONTRACT.md`의 발신 필드 규칙과 D-18)이 정한 것:

- SROS2로 노드·통신 권한을 강제하고, 작업 관리(D)가 인증된 발신자와 `sender_agent_id`·세션·세대·대상·허용 행동을 대조한다.
- Topic 이름 분리나 메시지에 적힌 ID만으로 인증했다고 보지 않는다.
- **실제 인증을 검증하기 전에는 ASSISTED를 금지한다.** 운영 중 ASSISTED로 올리는 요청도 인증 검증이 끝났을 때만 받는다.
- 맡는 곳: SROS2 설정·감독은 A4, D의 권한 검사는 D4, Agent 어댑터의 자격 증명 연결은 E3.

지금은 Topic 경로와 `sender_agent_id` 대조뿐이다([agent.md](agent.md)). 그래서 ASSISTED를 막아 두었고, 후보 선호 반영은 "인증 없음"을 밝힌 시뮬레이션 시험용 모드로만 돌렸다.

## 2. 막으려는 것

| 위협 | 지금 | 이 방안으로 |
|---|---|---|
| Agent가 아닌 프로세스가 제안·계획을 보낸다(같은 도메인의 아무 노드) | D가 받는다. `sender_agent_id`만 맞으면 통과 | DDS가 막는다. 권한 없는 쓰기는 작업 관리에 도착하지 않는다 |
| 한 Agent가 다른 Agent의 경로로 보낸다(운송 로봇 Agent가 `agent_robot_1/proposal`에) | D가 받는다 | DDS가 막는다. 그 경로의 쓰기 권한이 없다 |
| 정상 Agent가 메시지의 발신 필드를 바꿔 쓴다 | D가 거절한다(`AUTH_FAILED`) | 그대로 D가 거절한다(필드 대조는 남긴다) |
| Agent가 아닌 프로세스가 snapshot을 엿보거나 가짜 snapshot을 Agent에 보낸다 | 막지 않는다 | DDS가 막는다. snapshot은 작업 관리만 쓰고 정해진 Agent만 읽는다. 내용은 암호화한다 |
| 낡은 제안의 재전송 | D가 snapshot_id·장면 revision·세대·빈도 제한으로 거른다 | 그대로 둔다 |
| Agent 프로세스나 같은 도메인의 아무 프로세스가 로봇 제어 경로(구동 잠금, 속도 명령, 조작 Action 등)를 건드린다 | 막지 않는다. 시뮬레이션에서 잠금을 풀고 잠금을 우회해 바퀴를 돌렸다(9.2절) | **1단계에서는 막지 않는다.** 0단계(설정 결함 수정)와 2단계(제어 평면 보호)가 따로 필요하다(9.4절) |
| LLM이 지시를 어기는 답을 낸다 | 어댑터의 형식 검사와 D의 검증기 | 그대로(인증과 무관하다) |

인증이 보장하는 것은 "이 토픽에 쓴 것은 그 Agent의 자격 증명을 가진 프로세스다"까지다. 그 프로세스 안의 LLM이 옳은 말을 하는지는 지금처럼 검증기가 본다.

## 3. 이 PC에서 확인한 것

- 설치된 것: `sros2`(`ros2 security` 명령), Cyclone DDS 0.10.5의 보안 플러그인(`libdds_security_auth`·`_ac`·`_crypto`), OpenSSL 3.0.13. 따로 설치할 것은 없다.
- `ros2 security create_enclave`가 만드는 기본 거버넌스는 "인증되지 않은 참여자 허용 안 함, 모든 토픽 접근 제어·암호화"다. 그대로 쓰면 보안을 켠 노드는 보안을 켜지 않은 노드(Nav2, Gazebo, ros2_control 등)와 통신하지 못한다.
- 기본 권한은 모든 토픽을 허용한다(`rt/*`). 자격 증명만으로는 아무것도 제한되지 않으므로 권한 파일을 직접 써야 한다.
- 권한 파일은 만들 때의 도메인 번호(`ROS_DOMAIN_ID`)에 묶인다.

**혼합 구성 시험**(도메인 97, 시험용 키 저장소를 따로 만들어 한 뒤 지웠다). Agent 토픽만 보호하는 거버넌스와 Agent별 권한(4·5절의 형태)을 직접 써서 권한 CA로 서명했다.

| 경우 | 보낸 쪽 → 받는 쪽 | 결과 |
|---|---|---|
| 1 | 조작 로봇 Agent → 작업 관리, 제 토픽(`/fleet/agent/agent_robot_1/proposal`) | 받음 |
| 2 | 보안을 켜지 않은 프로세스 → 작업 관리, 같은 토픽 | 안 받음 |
| 3 | 운송 로봇 Agent → 작업 관리, 조작 로봇 Agent의 토픽 | 안 받음. 쓰는 쪽에서 `Failed to create publisher`(권한 없음) |
| 4 | 조작 로봇 Agent → 보안을 켜지 않은 프로세스, 같은 토픽(엿듣기) | 안 받음 |
| 5 | 조작 로봇 Agent → 보안을 켜지 않은 프로세스, 보호하지 않는 토픽(`/chatter`) | 받음 |
| 6 | 보안을 켜지 않은 프로세스 → 작업 관리, 보호하지 않는 토픽 | 받음 |

보안 노드(작업 관리·Agent)와 보안을 켜지 않은 노드가 한 도메인에서 섞여 돌 수 있고, 보호 토픽은 권한대로만 오간다. 시험은 `ros2 topic pub/echo`(`std_msgs/String`)로 했다. 실제 노드·메시지 형식과 운송 시나리오에서는 아직 돌리지 않았다.

## 4. 방안

| 방안 | 내용 | 판단 |
|---|---|---|
| A. 전부 보안 | 노드 100여 개(Clearpath·Gazebo·Nav2·MoveIt 포함) 모두에 자격 증명과 권한 | 하지 않는다. 남의 launch 파일이 띄우는 노드마다 enclave를 지정해야 하고, Gazebo 안의 ros2_control까지 걸린다. 권한 표를 노드마다 맞추는 일이 크고 깨지기 쉽다 |
| **B. Agent 평면만 보호(혼합)** | 작업 관리와 Agent 노드에만 보안을 켠다. 거버넌스가 Agent 토픽만 보호하고 나머지는 지금처럼 둔다 | **채택.** 설계가 요구하는 "Agent → D 발신자 인증"을 정확히 덮는다. 3절에서 동작을 확인했다 |
| C. Agent를 별도 도메인에 두고 중계 | Agent 전용 보안 도메인과 중계 노드 | 하지 않는다. 중계 노드가 새 신뢰 지점이 되고 지연이 는다 |

B의 대가: 보안을 켜지 않은 노드를 받아들이도록(`allow_unauthenticated_participants`) 거버넌스를 연다. 보호 토픽 밖(로봇 제어 등)은 지금과 같은 수준이다(8절).

## 5. 상세

### 5.1 enclave

| enclave | 노드 | 비고 |
|---|---|---|
| `/tandem_stow/task_manager` | `ts_operations/task_manager`(Agent 창구 포함) | D4 |
| `/tandem_stow/agent_central` | `ts_agent/central_agent` | E3 |
| `/tandem_stow/agent_robot_1` | `ts_agent/robot_agent`(조작) | E3 |
| `/tandem_stow/agent_robot_2` | `ts_agent/robot_agent`(운송) | E3 |
| `/tandem_stow/check_injector` | 통합 점검의 "신뢰 입력" 주입기 | 시험 전용. 설계: 개발 모의 시험은 신뢰 입력과 위조 입력을 명시적으로 주입한다 |
| (없음) | 위조 입력 주입기 | 시험 전용. 일부러 보안을 켜지 않고 띄운다(3절 경우 2) |

관제 화면(`dashboard_bridge`)이 Agent 상태를 보여 주게 되면 읽기만 하는 enclave를 따로 준다(지금은 Agent 토픽을 읽지 않는다).

### 5.2 거버넌스

도메인 규칙: 인증되지 않은 참여자 허용(`allow_unauthenticated_participants=true`), 인증된 참여자는 권한 검사(`enable_join_access_control=true`), 디스커버리·생존 신호·RTPS 전체 보호는 끔(`NONE`, 보안을 켜지 않은 노드가 디스커버리에 참여해야 한다).

토픽 규칙(위에서부터 처음 맞는 것):

| 토픽(DDS 이름) | 접근 제어 | 디스커버리 보호 | 메타데이터 | 데이터 |
|---|---|---|---|---|
| `rt/fleet/agent/*` | 읽기·쓰기 | 켬 | SIGN | ENCRYPT |
| `rt/*/agent/snapshot` | 읽기·쓰기 | 켬 | SIGN | ENCRYPT |
| `*`(나머지) | 없음 | 끔 | NONE | NONE |

ROS 토픽 `/x/y`는 DDS에서 `rt/x/y`다. 서비스·Action은 `rq/…`·`rr/…`이고 Agent 평면에는 없다.

### 5.3 권한

모두 `<default>DENY</default>`다. 보호하지 않는 토픽은 접근 제어 대상이 아니므로 적지 않는다(`rosout`, 파라미터 이벤트 등은 그대로 오간다).

| enclave | 쓰기 | 읽기 |
|---|---|---|
| task_manager | `rt/fleet/agent/snapshot`, `rt/fleet/agent/decision`, `rt/fleet/agent/receive_state`, `rt/*/agent/snapshot` | `rt/fleet/agent/*` |
| agent_central | `rt/fleet/agent/agent_central/*`(plan, reasoning_state) | `rt/fleet/agent/snapshot`, `…/decision`, `…/receive_state` |
| agent_robot_1 | `rt/fleet/agent/agent_robot_1/*`(proposal, reasoning_state) | `rt/robot_1/agent/snapshot`, `…/decision`, `…/receive_state` |
| agent_robot_2 | `rt/fleet/agent/agent_robot_2/*` | `rt/robot_2/agent/snapshot`, `…/decision`, `…/receive_state` |
| check_injector | `rt/fleet/agent/*`, `rt/*/agent/snapshot` | `rt/fleet/agent/*`, `rt/*/agent/snapshot` |

운송 로봇 Agent는 조작 로봇의 snapshot을 읽지 못하고, 중앙 Agent는 로봇별 snapshot을 읽지 않는다(설계: 로봇 Agent에는 그 로봇의 범위만 보인다).

### 5.4 키와 비밀

- **키 저장소는 작업공간 밖**에 둔다: `~/.ros/tandem_stow_keystore`(디렉터리 700, 키 파일 600). 깃에는 절대 넣지 않는다. 혹시 몰라 `.gitignore`에 `keystore/`와 `*.key.pem`도 넣는다.
- **`ros2 security`는 비밀 키를 누구나 읽을 수 있게 만든다**(확인: CA 비밀 키와 enclave의 `key.pem`이 `-rw-r--r--`, 디렉터리 `drwxr-xr-x`). 이 PC의 다른 계정이 CA 키를 읽으면 진짜와 똑같이 서명된 자격 증명을 만들 수 있다. 생성 스크립트가 만든 직후 `chmod -R go-rwx`를 하고, 작업 관리가 시작할 때 자기 enclave와 키 저장소의 권한을 확인해 느슨하면 `VERIFIED`로 올리지 않는다(5.6절).
- 저장소에는 **원본만** 둔다: `config/security/governance.xml`, `config/security/permissions.yaml`(5.3절의 표), 생성·서명 스크립트 `scripts/security_setup.sh`. 비밀이 아니다.
- 생성 스크립트가 하는 일: 키 저장소 만들기 → enclave 만들기 → 거버넌스·권한을 원본에서 만들어 권한 CA로 서명(`openssl smime -sign`) → enclave마다 복사 → 거버넌스 지문(SHA-256)을 출력. `create_enclave`의 기본 권한(모두 허용)은 반드시 덮어쓴다.
- CA의 비밀 키(`private/`)는 생성할 때만 쓴다. 운용 기계에는 enclave 디렉터리만 있으면 된다(실환경에서는 CA 키를 다른 곳에 보관).
- 유효 기간은 1년으로 짧게 둔다(기본은 10년). 권한의 기간은 실행 중에도 지켜진다(9.1절: 만료되는 순간 전달이 끊겼다).
- 폐기: 받는 쪽 enclave에 `crl.pem`(신원 CA가 서명한 폐기 목록)을 두면 폐기된 인증서의 상대와 연결하지 않는다(9.1절). ROS 계층(`rmw_dds_common`)이 이 파일을 읽어 Cyclone에 넘긴다. 노드가 시작할 때 읽으므로, 폐기를 반영하려면 받는 쪽 노드를 다시 띄운다(실행 중 다시 읽는지는 확인하지 않았다).
- 도메인 번호(77)가 권한에 들어간다. 도메인을 바꾸면 다시 생성한다.

### 5.5 기동

- `ROS_SECURITY_ENABLE`은 **보안 노드의 프로세스에만** 준다. 셸 전체(`env.sh`)에 주면 Nav2 등 모든 노드가 enclave를 찾다가 `Enforce`에서 뜨지 못한다.
- `scripts/env.sh`: `TS_SECURITY=1`이면 `TS_KEYSTORE`(기본 `~/.ros/tandem_stow_keystore`)를 확인하고, 보안 노드를 띄울 때 붙일 접두어를 만든다: `env ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE=…`.
- `scripts/demo_ops.sh`: 작업 관리·중앙 Agent·로봇별 Agent 넷만 그 접두어와 `--ros-args --enclave /tandem_stow/<이름>`으로 띄운다.
- 3절의 시험에서 Cyclone은 이 환경 변수만으로 보안 플러그인을 켰다. 지금의 `config/cyclonedds.xml`은 그대로 쓴다.

### 5.6 D4: 인증 상태와 ASSISTED 관문

DDS는 수신한 메시지를 쓴 쪽의 인증서를 응용에 알려 주지 않는다(rclpy에서 얻을 수 없다). 그래서 발신자 확인은 **"그 토픽에 쓸 권한이 그 enclave에만 있다"**로 한다. `agent_robot_1/proposal`로 받은 것은 `agent_robot_1` 자격 증명을 가진 프로세스가 쓴 것이다. 그 위에 지금의 대조(경로의 Agent = `sender_agent_id`, 세션, 수신 세대, 대상, 허용 행동)를 그대로 한다.

작업 관리가 시작할 때 "인증 상태"를 정해 기록한다(`auth_state`):

- `ENFORCED`: 자기 프로세스가 `ROS_SECURITY_ENABLE=true`, `STRATEGY=Enforce`, enclave가 `/tandem_stow/task_manager`이고, 키 저장소의 거버넌스 지문이 저장소의 원본으로 만든 것과 같다.
- `VERIFIED`: `ENFORCED`이고, 같은 지문으로 인증 점검(6절)을 통과한 기록이 있다(`log/auth_check.json`의 지문·시각·결과).
- `NONE`: 그 밖.

ASSISTED는 `VERIFIED`일 때만 받는다. 아니면 지금처럼 ADVISORY로 뜨고 사유를 기록한다. 운영 중 상향 요청도 같은 조건이다(D-18). 지금의 시뮬레이션 시험용 모드(`sim_apply_candidates`)는 `VERIFIED`가 되면 ASSISTED의 후보 선호 반영으로 옮기고 없앤다.

### 5.7 E3: Agent 어댑터

어댑터 노드가 자기 enclave로 뜬다. LLM(모의 또는 Ollama)은 어댑터 안에서 불리는 함수일 뿐 키에 닿지 않는다. Ollama와의 연결은 HTTP라 DDS 보안과 무관하다. 발신 필드(`sender_agent_id`, 세션, 세대)는 지금처럼 어댑터가 채운다.

## 6. 검증 계획

설계의 E-26(인증 검증 미완료·격리·shadow에서 ASSISTED 거절)과 E-24-A·E-25에 맞춘다. 새 점검 `scripts/check_auth.py`(시뮬레이션 없이, 약 5분):

| 경우 | 기대 |
|---|---|
| 정상: 각 Agent가 제 토픽으로 제안·계획 | 작업 관리가 받고 검증한다 |
| 보안을 켜지 않은 프로세스가 제안 경로에 보냄 | 작업 관리에 도착하지 않는다(기록 0건) |
| 다른 Agent의 자격 증명으로 남의 경로에 보냄 | 쓰기가 거부된다 |
| 보안을 켜지 않은 프로세스가 snapshot을 읽음 | 받지 못한다 |
| 신뢰 주입기가 `sender_agent_id`를 바꿔 보냄 | D가 `AUTH_FAILED`로 거절한다(필드 대조가 살아 있다) |
| 서명이 맞지 않는 권한 파일·기간이 지난 인증서 | 그 노드가 뜨지 않는다 |
| `auth_state`가 `ENFORCED`·`NONE`일 때 ASSISTED 요청 | ADVISORY로 뜨고 사유가 남는다 |
| `VERIFIED`일 때 ASSISTED 요청 | ASSISTED로 뜬다 |

이어서 지금의 Agent 통합 점검(21가지)과 운송 시연(ADVISORY, 4회)을 보안을 켠 채 돌려 회귀가 없는지 본다. 기동 시간과 제안이 도착하기까지의 지연을 보안 끈 상태와 견준다.

## 7. 작업 순서와 규모

| 단계 | 내용 | 규모 |
|---|---|---|
| 1 | 원본(거버넌스·권한 표)과 생성 스크립트, `.gitignore` | 반나절 |
| 2 | 기동 연결(`env.sh`, `demo_ops.sh`, 통합 점검의 주입기) | 반나절 |
| 3 | `check_auth.py`와 6절의 경우들 | 하루 |
| 4 | D4의 인증 상태와 ASSISTED 관문(`auth_state`, 기록, 상향 조건) | 반나절~하루 |
| 5 | 보안을 켠 회귀(통합 점검, 운송 시연 4회), 지연 측정 | 반나절 |
| 6 | 문서(agent.md의 한계 표, progress.md, README) | 반나절 |

모두 3~4일이다. ASSISTED에서 실제로 반영하는 범위(후보 선호만인지, 보류 요청·중앙 계획까지인지)는 4단계에서 정한다. 중앙 계획 반영은 작업 관리의 실행을 계획 형식으로 바꾸는 일이 먼저다([agent.md](agent.md)의 끝).

## 8. 남는 위험과 정할 것

- **보호 토픽 밖은 지금과 같다. 그리고 그쪽이 더 위험하다(9.2절).** Agent 평면을 지키는 것만으로는 로봇이 안전해지지 않는다. 같은 도메인의 아무 프로세스가 구동 잠금을 풀고, 잠금을 건너뛰어 바퀴를 돌리고, 안전 노드의 설정을 바꿀 수 있음을 시뮬레이션에서 확인했다. 9.3절의 순서로 막는다.
- 거버넌스가 인증되지 않은 참여자를 받아들인다. 설계의 "SROS2로 노드·통신 권한을 강제"를 Agent 평면에 한정해 해석한 것이다. 9.3절의 2단계까지 가야 설계의 뜻에 가깝다.
- CA 키를 누가 어디에 보관할지(실환경). 이 PC에서는 사용자 계정 아래에 둔다.
- 실제 로봇은 여러 기계다. 기계마다 enclave를 나눠 배포해야 하고, 멀티캐스트 디스커버리와 시계 동기(인증서·권한 유효 기간, 9.1절에서 기간은 UTC로 해석됐다)를 다시 본다. 시뮬레이션에서는 확인할 수 없다.
- 키를 훔친 공격자는 막지 못한다. 자격 증명은 그 파일을 가진 프로세스를 그 Agent로 본다. 파일 권한(5.4절), 로봇 소프트웨어 전용 계정, 실환경에서는 하드웨어 보안 모듈을 검토한다.

## 9. 추가 검토 (2026-11-28)

로봇이 장악되면 위험이 크므로 남겨 둔 "확인 필요"를 실제로 시험하고, 보호 밖의 경로를 따져 보았다. 9.1은 3절과 같은 시험용 키 저장소(도메인 97, 끝난 뒤 지웠다), 9.2는 시뮬레이션(운송 로봇 robot_2, 바깥 프로세스는 `ros2` 명령)이다.

### 9.1 SROS2 자체

| 시험 | 결과 |
|---|---|
| 기간이 지난 권한으로 시작 | 노드가 뜨지 않는다: `Permissions validity period expired … rmw_create_node: failed to create DDS participant`. 기간은 UTC로 해석됐다 |
| 실행 중에 권한이 만료(30초 뒤로 만든 권한, 2 Hz로 계속 보냄) | 만료 전 50건 전달, 만료 뒤 0건 |
| 사칭: 공격자가 만든 CA로 `CN=/ts/agent_robot_1` 인증서와 모든 토픽 권한을 만들어 보냄 | 작업 관리가 받지 않는다. snapshot 엿듣기도 실패 |
| 폐기: 조작 로봇 Agent의 인증서를 폐기 목록에 넣고 작업 관리 enclave에 `crl.pem` | 거부(`certificate revoked`). 폐기하지 않은 운송 로봇 Agent는 그대로 전달 |
| 디스커버리: 보안 노드끼리 보호 토픽을 주고받는 동안 보안을 켜지 않은 프로세스의 `ros2 topic list` | 보호 토픽이 보이지 않는다 |
| 지연: 보호 토픽으로 왕복 200회(제안 → 작업 관리 → snapshot) | 보안 끔 중앙값 0.46 ms(95% 0.66), 켬 0.54 ms(95% 0.72). 차이 0.08 ms |
| 키 파일 권한 | **비밀 키가 누구나 읽기 가능**(5.4절에 대책) |

### 9.2 보호 밖의 경로: 실제로 해 본 것

운송 로봇에 인계 잠금(`handover`, 실행기가 싣고 내릴 때 거는 것)을 건 상태에서, 작업 관리·실행기와 무관한 프로세스로:

| 시도 | 결과 |
|---|---|
| 정상 경로(`cmd_vel_request` → 구동 게이트)로 4초 회전 명령 | 돌지 않음(0.0도). 게이트가 막는다 |
| **원격 조종 입력(`joy_teleop/cmd_vel`)으로 4초 회전 명령** | **돌았다(약 70도, 최대 0.61 rad/s).** 게이트를 거치지 않는다 |
| 그동안 구동 게이트의 구동 상태 | 돌기 시작하자 "정지 미확인(STOPPING)"으로 바뀌었다. 상대 로봇의 실행기는 이것으로 조작을 중단시킨다. 알아채기는 하지만 막지는 못한다 |
| **구동 잠금 서비스(`set_drive_lock`)로 `handover` 해제** | **풀렸다**(`accepted=True`, 잠금 주체가 빔) |
| **구동 게이트의 고장 주입 매개변수 `inject_gain`을 1.0 → 3.0** | **바뀌었다.** 게이트는 이 값을 실행 중에 읽어 나가는 명령에 곱한다 |

원인:

- 차체의 명령 다중화(Clearpath `twist_mux`)가 원격 조종 입력(`joy_teleop` 우선순위 10, `rc_teleop` 12, `twist_marker_server` 8)을 구동 게이트의 출력(`cmd_vel`, 우선순위 1)보다 높게 받는다. 게이트 주석에도 "사람이 cmd_vel에 직접 쓰는 것까지 막지는 못한다"고 적혀 있다. 원격 조종 입력은 그보다 더 위에 있다.
- 잠금 서비스는 누가 불렀는지 모른다(DDS 보안 없이는 알 수 없다). `holder` 이름만 맞으면 누구든 푼다.
- 고장 주입 매개변수가 일반 매개변수라 바깥에서 바꿀 수 있다.

### 9.3 보호 밖의 경로: 따져 본 것(시험하지 않음)

| 경로 | 바깥 프로세스가 할 수 있는 것 | 결과 |
|---|---|---|
| `/<robot>/actuation_state`(구동 게이트 → 실행기) | "실제 정지 확인"을 거짓으로 낸다 | 상대 로봇이 움직이는데 조작 로봇이 팔을 적재함에 넣을 수 있다. 실행기 인계 잠금의 근거가 무너진다 |
| 팔·집게 제어기 Action(`arm_0_joint_trajectory_controller/follow_joint_trajectory`, 집게) | 팔을 바로 움직인다 | 조작 서버·실행기의 확인을 모두 건너뛴다. 기동 스크립트도 이 Action으로 팔을 접는다 |
| `manipulate_object`(조작 서버) | 조작을 바로 시킨다 | 실행기의 인계 잠금·정지 확인을 건너뛴다 |
| `execute_local_task`, `dock_at_pose`, Nav2의 `navigate_to_pose` | 실행·주행을 시킨다 | 실행기는 잠금을 확인하고 주행은 게이트를 거치지만, 작업 관리 몰래 로봇을 부린다 |
| `/<robot>/load_state` | 적재 판정을 거짓으로 낸다 | 작업 관리가 싣지 않은 물품을 실었다고 보고 출발시킬 수 있다 |
| `/<robot>/amcl_pose`, `battery_state`·`battery_low`, `battery/reset` | 위치·잔량을 거짓으로 낸다 | 배정·충전 판단이 틀어진다. 저전력 보류가 거짓으로 나거나 빠진다 |
| `/inbound/receipts` | 없는 입고를 등록한다 | 가짜 작업이 생긴다 |
| `platform/emergency_stop`(차체의 비상 정지 잠금) | 잠금을 건다 | 멈추게 할 수 있다(서비스 거부). 시뮬레이션에서는 발행자가 없다 |
| 조작 서버의 매개변수(`inject_grasp_failures`, `verify_holding` 등) | 바꾼다 | 시작할 때만 읽는 값은 효과가 없다. 실행 중에 읽는 값이 있는지 노드마다 확인해야 한다 |

### 9.4 순서

**0단계: SROS2와 무관하게 지금 고칠 것(설정·코드의 결함).** 실제 로봇에 올리기 전에 반드시.

1. 바퀴로 가는 길이 구동 게이트 하나뿐이게 한다. 원격 조종 입력은 게이트의 입력(`cmd_vel_request` 쪽)으로 보내고, 게이트의 출력만 차체 제어기로 간다. 실기에서 원격 조종이 필요하면 게이트 뒤가 아니라 게이트 앞에 둔다(잠금이 원격 조종에도 걸리게).
2. 고장 주입 매개변수(구동 게이트의 `inject_*`, 조작 서버의 `inject_grasp_failures` 등)는 시작할 때 시험 모드를 켰을 때만 받고, 실행 중에는 바꾸지 못하게 한다(읽기 전용).
3. 소프트웨어와 무관한 물리 비상 정지(하드웨어 E-stop)를 둔다. 이 설계의 어떤 소프트웨어 장치보다 앞선다.
4. 작업 관리의 입력에 기본 상식 검사를 더한다(적재 판정이 실행기 결과와 어긋나면 멈춤, 입고는 등록된 입고 장치만). 인증이 아니라 피해를 줄이는 것이다.

**0단계 진행(2026-11-28).** 1·2번과 가로채기 감지를 넣었다(9.5절). 3번(물리 비상 정지)은 실제 로봇의 일이라 시뮬레이션에서 하지 않았다. 4번(작업 관리 입력의 상식 검사)은 하지 않았다.

**1단계: Agent 평면(이 문서 5~7절).** 3~4일.

**2단계: 제어 평면을 보호 토픽에 넣는다.** 설계의 "SROS2로 노드·통신 권한을 강제"에 가까워지는 단계다.

- 보호할 것: 구동 잠금 서비스, `actuation_state`, 차체로 가는 속도 명령(게이트 출력과 원격 조종 입력), `manipulate_object`·`execute_local_task`·`dock_at_pose`, 팔·집게 제어기 Action, `load_state`, `/inbound/receipts`, 안전 노드의 매개변수 서비스.
- 보안을 켜야 할 노드: 구동 게이트, 실행기 둘, 조작 서버, 정밀 정차 서버, 전원, 작업 관리, MoveIt(`move_group`, 팔 제어기 Action을 부른다), Nav2(`cmd_vel_request`를 쓴다), 그리고 차체 쪽(`twist_mux`와 Gazebo 프로세스 안의 ros2_control). 차체 쪽은 Clearpath의 launch가 띄우므로 프로세스 단위로 enclave를 주는 방법(`ROS_SECURITY_ENCLAVE_OVERRIDE`)을 먼저 시험해야 한다.
- 규모: 1~2주로 본다. 노드마다 권한 표를 맞추는 일과 기동 순서 문제가 크다. 시험해 보기 전에는 장담하지 못한다.

**운용(모든 단계).** 키 파일 권한(5.4절), 로봇 소프트웨어 전용 계정, 도메인 번호는 보안 수단이 아님(섞임 방지일 뿐), 네트워크 분리(WSL을 미러 모드로 바꾸면 멀티캐스트가 같은 망에 나간다), Ollama는 필요한 주소에만 열기(`OLLAMA_HOST=0.0.0.0`은 같은 망 전체에 LLM을 연다).

### 9.5 0단계에서 고친 것과 다시 해 본 결과

| 고친 곳 | 내용 |
|---|---|
| `robots/robot_*/robot.yaml` | 차체 명령 다중화(`twist_mux`)의 원격 조종 입력 셋(joy·rc·interactive marker)을 모두 구동 게이트의 출력(`cmd_vel`)에 묶었다(`platform.extras.ros_parameters`). Clearpath 생성기가 기동할 때마다 `platform/config/twist_mux.yaml`을 다시 만들므로 그 파일이 아니라 `robot.yaml`에 둔다. **원격 조종은 이제 게이트의 입력(`cmd_vel_request`)으로 보내야 한다.** 비상 정지 등 잠금(lock) 입력은 그대로다 |
| `launch/nav2.launch.py` | 도킹 서버(`opennav_docking`)가 게이트를 거치지 않고 `cmd_vel`에 바로 쓰고 있었다(아래의 발행자 감시가 찾았다). `nav2_bringup`이 다른 주행 노드처럼 돌려 두지 않았다. 모든 노드의 `cmd_vel`을 `cmd_vel_nav`로 돌려 속도 평활 → 충돌 감시 → `cmd_vel_request` → 게이트로 가게 했다 |
| 구동 게이트 | 고장 주입(`inject_*`)은 시작할 때 `allow_fault_injection`을 켰을 때만 받는다(`TS_ALLOW_FAULT_INJECTION=true`, 제어 이상 탐지 시연만 켠다). 실행 중 매개변수 변경은 그 밖에 모두 거절한다. 속도 상한을 배율을 곱한 뒤에 자른다(전에는 자른 뒤에 곱해 배율을 키우면 상한을 넘었다) |
| 구동 게이트: 발행자 감시 | 1초마다 `cmd_vel`(자기와 Gazebo 중계만), `platform/cmd_vel`(명령 다중화만), `actuation_state`(자기만)의 발행자를 본다. 다른 노드나 같은 이름이 둘이면 가로채기로 보고, 다시 띄울 때까지 0만 내고 구동 상태를 UNKNOWN, 잠금 주체에 `tamper`를 낸다 |
| 실행기 | 조작·잠금 해제를 맡기 전과 맡는 동안, 자기와 상대 로봇의 `actuation_state` 발행자가 그 로봇의 구동 게이트 하나뿐인지 본다. 아니면 그 상태를 믿지 않는다(`ERROR_PARTNER_NOT_READY` 또는 `ERROR_NOT_STOPPED`). 실행 중 매개변수 변경을 거절한다 |
| 조작 서버, 정밀 정차 서버, 저전력 감시 | 실행 중 매개변수 변경을 거절한다. 저전력 감시는 기준값을 실행 중에 읽고 있었다 |

같은 공격을 다시 했다(시뮬레이션, 바깥 프로세스는 `ros2` 명령):

| 시도 | 고치기 전 | 고친 뒤 |
|---|---|---|
| 기동 직후 가로채기 오탐 | | 없음(도킹 서버를 고친 뒤) |
| 인계 잠금 중 원격 조종 입력으로 4초 회전 | 약 70도 | **0도** |
| 매개변수 바꾸기(게이트 `inject_gain`·`max_linear_mps`, 저전력 감시 `low_threshold`, 실행기 `state_timeout`, 조작 서버 `verify_holding`) | 바뀜 | **모두 거절** |
| 정상 조작(두 로봇 잠금 → 조작 로봇 실행기에 팔 접기) | | 성공 |
| 거짓 "실제 정지 확인"을 내면서 같은 조작 | (해 보지 않음) | **실행기가 거절**(`ERROR_PARTNER_NOT_READY`, 예상하지 않은 발행자). 상대 로봇의 게이트도 감지 |
| 게이트 출력(`cmd_vel`)에 직접 4초 회전 | 약 69도 | **6.6도**에서 감지하고 세움 |

**남은 것(0단계로는 못 막는다).** 마지막 줄처럼 감지까지 1초 안팎이 걸리고 그동안은 움직인다. 구동 잠금 서비스는 여전히 누구나 풀 수 있고(부른 쪽을 가릴 수 없다), 팔·집게 제어기 Action과 `manipulate_object`도 직접 부를 수 있다. 노드 이름을 속이고 진짜 노드를 죽인 뒤 그 자리에 들어오는 공격은 발행자 감시로 잡지 못한다. 이것들은 2단계(SROS2로 제어 평면 보호)의 몫이다.

**권하는 순서: 0단계 → 1단계 → 2단계.** 0단계가 가장 싸고 가장 위험한 구멍을 막는다. 1단계만 하고 ASSISTED를 열면, Agent의 의견은 지키는데 바퀴와 팔은 지금처럼 열려 있다. 그래서 **ASSISTED를 여는 조건에 0단계 완료도 넣기를 권한다.**
