# 로봇 한 대의 위치 이상 탐지 결과. 발행: 그 로봇의 탐지 노드(ts_localization_ml/localization_monitor),
# 로봇 namespace 아래 localization_anomaly.
# 설계 4.2절: 위치 추정(AMCL)이 믿을 만한지를 알리는 진단 보조다. 위치 추정 자체를 대신하지 않고, 이 값으로 로봇을 세우지 않는다.
builtin_interfaces/Time stamp
string robot_id
bool model_available             # 학습된 모델을 읽었는가. false면 아래 값은 의미가 없다
bool evaluated                   # 이번 구간을 판정했는가(로봇이 가만히 있었거나 관측이 모자란 구간은 판정하지 않는다)
float32 anomaly_score            # 0~1, 클수록 이상(Isolation Forest 점수)
float32 threshold                # 이 값을 넘으면 그 구간을 이상으로 본다(학습 자료 점수의 분위수)
bool window_anomalous            # 이번 구간이 이상인가(점수가 기준값을 넘었거나 특징 하나가 정상 범위 밖)
bool anomalous                   # 경보: 최근 판정 구간 여럿 가운데 다수가 이상일 때만 true
string furthest_feature          # 정상에서 가장 멀리 벗어난 특징의 이름(사람이 원인을 짐작하는 데 쓴다)
float32 scan_dist                # 라이다 끝점에서 지도의 가장 가까운 장애물까지의 평균 거리(m). 추정이 맞으면 작다
float32 cov_xy                   # AMCL이 보고한 위치 분산의 크기(m)
