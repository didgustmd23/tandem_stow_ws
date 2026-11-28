"""집기 한 번의 특징: 집기 전에 카메라 인식 결과만으로 알 수 있는 값들.

인식 노드(ts_perception/box_detector)가 내는 진단 문자열(perception/box_info)과, 집으려던 예상 지점,
접근 높이로 만든다. 가제보의 실제 값(상자의 진짜 크기·방향)은 쓰지 않는다: 운용 중에는 알 수 없는 값이다.

설계 4.3절의 입력 예와의 대응
  물체 크기        height, rect_short, rect_long
  상대 거리        reach (팔 받침에서 물체까지의 수평 거리)
  접근각           bearing (팔 받침에서 본 물체의 방향), angle (물체가 집게 축에서 돌아간 각도)
  접근 거리        approach_height
  목표 편차        deviation (예상 지점과 인식된 위치의 차이)
  표면 기울기      없음: 받침면이 수평인 곳에서만 집는다(인식 노드가 카메라가 수직일 때만 결과를 낸다)
  물체 종류        없음: 다루는 물체가 상자 한 종류다. 크기는 위의 값들로 들어간다

집는 방법(집기 후보)
  OBSERVED는 인식 결과에서 나온 값이고, 집게를 고정 방향으로 내릴 때(fixed)의 모습이다.
  turn은 집게를 상자에 맞춰 돌린 각의 크기(도)다. fixed면 0이다. 돌려서 집을 때(aligned)는 집게에서 본 상자가
  돌아가 있지 않으므로 turned_features가 angle을 0으로, 집게 축 방향의 폭을 상자의 변 길이로 바꾼다.
  돌린 집기를 실제로 해 보니 큰 상자에서 "돌아가 있지 않은 같은 상자"보다 덜 성공했다. turn이 그 차이를 싣는다.
"""
import math
import re

OBSERVED = ['height', 'rect_short', 'rect_long', 'angle', 'fill', 'size_u', 'size_v',
            'reach', 'bearing', 'deviation', 'approach_height']
FEATURES = OBSERVED + ['turn']

ARM_X = 0.20                 # 차체 기준 팔 받침의 앞쪽 위치(m)
DEFAULT_APPROACH = 0.12      # 조작 서버의 기본 접근 높이(m). Goal의 approach_height_m이 0이면 이 값이다

_NUMBER = r'[-+]?\d+(?:\.\d+)?'
_FIELD = re.compile(rf'(\w+)=(\({_NUMBER}(?:,{_NUMBER})*\)|{_NUMBER})')


def parse_info(text):
    """box_info 문자열 → 사전. 괄호로 묶인 값은 튜플, 나머지는 실수다."""
    out = {}
    for key, value in _FIELD.findall(text or ''):
        out[key] = tuple(float(v) for v in value.strip('()').split(',')) if value.startswith('(') else float(value)
    return out


def grasp_features(info, expected_xy, approach_height=0.0):
    """인식 결과(parse_info의 사전)와 예상 지점(차체 기준 x, y) → FEATURES 순서의 값 목록.
    필요한 항목이 빠져 있으면 None(예: 모양 정보가 없는 옛 인식 노드)."""
    try:
        cx, cy, _ = info['center']
        size_u, size_v = info['size']
        short, long = info['rect']
        values = {
            'height': info['height'], 'rect_short': short, 'rect_long': long,
            'angle': info['angle'], 'fill': info['fill'], 'size_u': size_u, 'size_v': size_v,
            'reach': math.hypot(cx - ARM_X, cy), 'bearing': abs(math.atan2(cy, cx - ARM_X)),
            'deviation': math.hypot(cx - expected_xy[0], cy - expected_xy[1]),
            'approach_height': approach_height if approach_height > 0.0 else DEFAULT_APPROACH,
            'turn': 0.0,
        }
    except (KeyError, TypeError, ValueError):
        return None
    row = [float(values[name]) for name in FEATURES]
    return row if all(math.isfinite(v) for v in row) else None


def turned_features(row, turn_deg):
    """고정 방향의 특징(FEATURES 순서) → 집게를 turn_deg만큼 돌려 상자에 맞췄을 때의 특징."""
    values = dict(zip(FEATURES, row))
    values.update(angle=0.0, size_u=values['rect_long'], size_v=values['rect_short'], turn=abs(float(turn_deg)))
    return [values[name] for name in FEATURES]
