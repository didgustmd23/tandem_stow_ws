# 문서

| 문서 | 내용 |
|---|---|
| [progress.md](progress.md) | 진행 현황: 끝난 것, 한계가 있는 것, 아직 안 한 것, 알려진 문제, 저장소 상태, 다음에 할 것 |
| [scenarios/](scenarios/README.md) | 설계 13절 시나리오(TC·E·P) 대조표와 유즈케이스, 시나리오별 시퀀스 다이어그램(Mermaid) |
| [holds.md](holds.md) | 보류·실패 종료·격리·알림(설계 4단계)과 사후 조치(실제 상태 대조 뒤 해제) |
| [ledger.md](ledger.md) | 실행 원장과 재시작 복원(설계 5단계 첫 항목) |
| [lease.md](lease.md) | 실행 lease와 중복 실행 막기(설계 5단계 둘째 항목), 조작 중 lease 철회 시험 |
| [supervisor.md](supervisor.md) | 프로세스 감독(설계 5-B): 공용 감독기, 시험 하네스, 재시작 원장, E-20 결과, 한계 |
| [fleet.md](fleet.md) | Fleet과 역할별 예비 재배정(설계 5-C): 4대 구성, 재배정 조건, 1·2·4대 부하(P2), 4대 운영(P3), E-33 결과, 프로세스 합치기, 두 팀 동시 운영(P6), 한계 |
| [gazebo_speed.md](gazebo_speed.md) | 가제보·ROS 2 다수 로봇 시뮬레이션 속도 조정의 근거: MPPI 설정, 카메라 lazy 중계, 라이다 주기, 다른 프로젝트 방식, 옮길 때의 조건과 출처 |
| [time.md](time.md) | 시간 유효성(설계 6·7.6절, E-16): sim time 정지·역행·RTF 이탈 감시와 재동기화 |
| [locations.md](locations.md) | 등록 지점과 지도 버전(설계 7.12절, E-32): 지점 revision, 비활성, 배치 다시 읽기, 진행 중 작업의 예약 옮기기, 지도 채택, Agent 검증 |
| [reobserve.md](reobserve.md) | 재관측 이동(설계 9.7절, E-21): 상자가 예상 지점에서 벗어났을 때 다시 정차해 집기 |
| [auth-design.md](auth-design.md) | 발신자 인증 설계: 위협, 단계별 대책, 0단계 수정 결과 |
| [agent-auth.md](agent-auth.md) | 발신자 인증 1단계: Agent 평면 SROS2, 인증 상태와 ASSISTED 관문 |
| [control-auth.md](control-auth.md) | 발신자 인증 2단계: 제어 평면(구동·상태 입력·Action·제어 서비스·운영자 요청) 보호 |
| [agent.md](agent.md) | E 계층(LLM Agent): 지금 있는 것, 실행, 구조, 작업 관리의 검증, 검증 결과, 설계와 다른 점 |
| [ml.md](ml.md) | ML 항목: 이동시간 예측(XGBoost)과 위치 이상 탐지(Isolation Forest)의 구성, 평가 결과, 한계. 가상환경과 자료 수집 |
| [reports/](reports/) | 모델별 전처리·학습·평가 보고서(노트북 5개) |
| [experiments.md](experiments.md) | 실험 기록: 가제보 메모리 누수, 렌더링 어댑터 비교, 제어 이상 탐지기 조정, Isaac Sim 주행과 AMCL 센서 모형, Isaac Sim 조작 연결, 가제보 4대 속도·통신 설정, Agent 측정(부하·LLM·VLM·의견 대기), Isaac 운반 중 목적지 변경 |
| [nvidia-investigation.md](nvidia-investigation.md) | 라이다 메모리 누수에서 NVIDIA까지 좁혀 간 조사 과정과 결과 |
| [../isaac/windows/README.md](../isaac/windows/README.md) | Isaac Sim(Windows) 준비와 실행: 작업 폴더, 로봇 USD 가져오기, 창고 장면, 실행 명령 |

설계 기준 문서는 이 저장소 밖에 있다(`~/ax_ws/docs/design/DETAILED_DESIGN.md`). 여기 문서는 그 설계를 어디까지 구현했고 무엇을 재 봤는지를 적는다.

수치는 모두 이 개발 환경에서 잰 것이다: Windows 11 + WSL2(Ubuntu 24.04), ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Mesa 25.2.8(D3D12), NVIDIA RTX 5080(드라이버 621.01) + AMD 내장 GPU, WSL 메모리 한도 약 16 GB. Isaac Sim 6.1은 같은 PC의 Windows에서 돌렸다(WSL 메모리 한도 밖, 약 9 GB).
