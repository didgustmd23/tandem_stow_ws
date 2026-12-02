# 문서

| 문서 | 내용 |
|---|---|
| [progress.md](progress.md) | 진행 현황: 끝난 것, 한계가 있는 것, 아직 안 한 것, 다음에 할 것 |
| [scenarios/](scenarios/README.md) | 설계 13절 시나리오(TC·E·P) 대조표와 유즈케이스, 시나리오별 시퀀스 다이어그램(Mermaid) |
| [supervisor.md](supervisor.md) | 프로세스 감독(설계 5-B): 공용 감독기, 시험 하네스, 재시작 원장, E-20 결과, 한계 |
| [fleet.md](fleet.md) | Fleet과 역할별 예비 재배정(설계 5-C): 4대 구성, 재배정 조건, 1·2·4대 부하(P2), 4대 운영(P3), E-33 결과, 두 팀 동시 운영(P6), 한계 |
| [agent.md](agent.md) | E 계층(LLM Agent): 지금 있는 것, 실행, 구조, 작업 관리의 검증, 검증 결과, 설계와 다른 점 |
| [ml.md](ml.md) | ML 항목: 이동시간 예측(XGBoost)과 위치 이상 탐지(Isolation Forest)의 구성, 평가 결과, 한계. 가상환경과 자료 수집 |
| [experiments.md](experiments.md) | 실험 기록: 가제보 메모리 누수 조사, 렌더링 어댑터 비교, 제어 이상 탐지기 조정 |
| [nvidia-investigation.md](nvidia-investigation.md) | 라이다 메모리 누수에서 NVIDIA까지 좁혀 간 조사 과정과 결과 |

설계 기준 문서는 이 저장소 밖에 있다(`~/ax_ws/docs/design/DETAILED_DESIGN.md`). 여기 문서는 그 설계를 어디까지 구현했고 무엇을 재 봤는지를 적는다.

수치는 모두 이 개발 환경에서 잰 것이다: Windows 11 + WSL2(Ubuntu 24.04), ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Mesa 25.2.8(D3D12), NVIDIA RTX 5080(드라이버 621.01) + AMD 내장 GPU, WSL 메모리 한도 약 16 GB.
