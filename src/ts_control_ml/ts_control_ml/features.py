"""주행 제어 신호의 한 구간(창)에서 특징을 뽑는다. ROS에 의존하지 않는 순수 함수(단위 테스트 대상).

입력은 같은 간격(dt)으로 잰 신호들이다.
  v_cmd, w_cmd   주행 명령(선속도·각속도). 최종 구동 게이트에 들어가는 요청값
  v_odom, w_odom 실제 속도(바퀴 주행 기록과 관성 센서를 합친 추정값)
  v_wheel, w_wheel 바퀴 회전만으로 계산한 속도
  accel          관성 센서가 잰 앞뒤 방향 가속도
"""
import numpy as np

FEATURES = [
    'cmd_v_abs',          # 명령 선속도 크기의 평균
    'cmd_w_abs',          # 명령 각속도 크기의 평균
    'v_err_mean',         # (명령 − 실제) 선속도의 평균: 양수면 덜 나간다
    'v_err_std',          # 그 흩어짐
    'w_err_abs',          # |명령 − 실제| 각속도의 평균
    'w_err_std',
    'v_gain',             # 실제 선속도가 명령의 몇 배인가(1이면 그대로 따른다)
    'w_gain',
    'lag_s',              # 명령에 실제가 뒤따르는 시간(초)
    'wheel_v_mismatch',   # 바퀴 계산 속도와 실제 속도의 차이: 바퀴가 헛돌면 커진다
    'wheel_w_mismatch',
    'accel_mismatch',     # 바퀴 가속과 관성 센서 가속의 차이: 바퀴만 빨라지고 차체는 안 따라오면 커진다
    'cmd_v_rough',        # 명령이 출렁이는 정도(제어기가 흔들릴 때 커진다)
    'cmd_w_rough',
]
# 모델이 실제로 보는 특징. 나머지는 기록만 한다(사람이 볼 때와 구성을 다시 고를 때 쓴다).
# 14개를 모두 넣었을 때는 구동력이 절반으로 떨어져도(v_gain 0.5) 점수가 기준을 넘지 못했다: Isolation Forest는
# 특징 몇 개만 벗어난 점을 잘 가려내지 못하고, 고장과 무관하게 넓게 퍼지는 특징이 많을수록 더 그렇다.
# 명령 크기(cmd_*_abs)처럼 "무엇을 하고 있었나"를 나타낼 뿐인 특징과 서로 겹치는 특징을 뺐다.
# 2026-11-20 기록으로 비교: 14개·분위 0.99 → 구동력 저하 구간의 31%만 이상으로 봄, 7개·분위 0.97 → 87%.
MODEL_FEATURES = ['v_gain', 'w_gain', 'lag_s', 'v_err_std', 'w_err_abs', 'wheel_w_mismatch', 'accel_mismatch']
MIN_CMD_V, MIN_CMD_W = 0.03, 0.05     # 이보다 작은 명령뿐인 구간은 판정하지 않는다(가만히 있는 구간)
MAX_LAG_S = 1.0


def gain(cmd, actual):
    power = float(np.dot(cmd, cmd))
    return float(np.dot(actual, cmd)) / power if power > 1e-4 * len(cmd) else 1.0


def lag(cmd, actual, dt):
    """실제를 몇 초 당겼을 때 명령과 가장 잘 겹치는가. 명령이 거의 변하지 않으면 0."""
    if cmd.std() < 0.02:
        return 0.0
    best, best_score = 0, -np.inf
    for shift in range(0, int(MAX_LAG_S / dt) + 1):
        n = len(cmd) - shift
        if n < len(cmd) // 2:
            break
        # 겹치는 부분끼리의 상관계수(부분마다 평균을 빼고 크기를 맞춘다: 잘려 나간 부분 때문에 치우치지 않게)
        c, a = cmd[:n] - cmd[:n].mean(), actual[shift:] - actual[shift:].mean()
        size = float(np.linalg.norm(c) * np.linalg.norm(a))
        score = float(np.dot(c, a)) / size if size > 1e-9 else 0.0
        if score > best_score + 1e-9:
            best, best_score = shift, score
    return best * dt


def smooth(x, n=5):
    return np.convolve(x, np.ones(n) / n, mode='same')


def window_features(v_cmd, w_cmd, v_odom, w_odom, v_wheel, w_wheel, accel, dt):
    """한 구간의 특징 벡터와 '판정할 구간인가'를 돌려준다. 순서는 FEATURES와 같다."""
    v_cmd, w_cmd, v_odom, w_odom, v_wheel, w_wheel, accel = (
        np.asarray(x, dtype=float) for x in (v_cmd, w_cmd, v_odom, w_odom, v_wheel, w_wheel, accel))
    cmd_v_abs, cmd_w_abs = float(np.abs(v_cmd).mean()), float(np.abs(w_cmd).mean())
    # 더 많이 움직인 축으로 지연을 잰다
    turn = w_cmd.std() * 0.5 > v_cmd.std()
    wheel_accel = smooth(np.gradient(v_wheel, dt))
    values = [
        cmd_v_abs, cmd_w_abs,
        float((v_cmd - v_odom).mean()), float((v_cmd - v_odom).std()),
        float(np.abs(w_cmd - w_odom).mean()), float((w_cmd - w_odom).std()),
        gain(v_cmd, v_odom), gain(w_cmd, w_odom),
        lag(w_cmd, w_odom, dt) if turn else lag(v_cmd, v_odom, dt),
        float(np.abs(v_wheel - v_odom).mean()), float(np.abs(w_wheel - w_odom).mean()),
        float(np.abs(wheel_accel - smooth(accel)).mean()),
        float(np.diff(v_cmd).std()), float(np.diff(w_cmd).std()),
    ]
    return np.array(values), bool(cmd_v_abs > MIN_CMD_V or cmd_w_abs > MIN_CMD_W)
