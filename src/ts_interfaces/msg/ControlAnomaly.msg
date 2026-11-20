# 로봇 한 대의 제어 이상 탐지 결과. 발행: 그 로봇의 탐지 노드(ts_control_ml/control_monitor), 로봇 namespace 아래 control_anomaly.
# 설계 4.1절: 정상 분포에서 벗어난 동작을 알리는 진단 보조다. 이 값으로 로봇을 세우지 않는다.
builtin_interfaces/Time stamp
string robot_id
bool model_available             # 학습된 모델을 읽었는가. false면 아래 값은 의미가 없다
bool evaluated                   # 이번 구간을 판정했는가(로봇이 가만히 있던 구간은 판정하지 않는다)
float32 anomaly_score            # 0~1, 클수록 이상(Isolation Forest 점수)
float32 threshold                # 이 값을 넘으면 그 구간을 이상으로 본다(학습 자료 점수의 분위수)
bool window_anomalous            # 이번 구간이 기준값을 넘었는가
bool anomalous                   # 경보: 최근 판정 구간 여럿 가운데 다수가 이상일 때만 true
string furthest_feature          # 정상 범위에서 가장 멀리 벗어난 특징의 이름(사람이 원인을 짐작하는 데 쓴다)
