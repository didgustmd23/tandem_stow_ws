# 집기 성공 확률 추정(ts_grasp_ml/grasp_estimator). 인식된 상자 하나를 지금 집으면 성공할 확률이다.
# 참고값이다: 집을지 말지는 조작 서버와 작업 관리가 정하고, 실패는 조작 서버의 보유 확인이 가려낸다.
builtin_interfaces/Time stamp
string robot_id
bool model_available          # 모델을 읽었는가. false면 probability를 쓰면 안 된다
bool evaluated                # 이번 인식 결과로 특징을 만들 수 있었는가. false면 probability를 쓰면 안 된다
float32 probability           # 0~1
string source                 # 'xgboost' 또는 'baseline'(XGBoost가 없거나 입력이 학습 범위 밖)
# 추정에 쓴 주요 특징(진단용)
float32 reach                 # 팔 받침에서 물체까지의 수평 거리(m)
float32 angle                 # 물체가 집게 축에서 돌아간 각도(도, 0~45)
float32 rect_short            # 윗면의 짧은 변(m)
float32 rect_long             # 윗면의 긴 변(m)
float32 deviation             # 예상 지점과 인식된 위치의 차이(m)
