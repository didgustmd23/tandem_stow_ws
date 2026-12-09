"""조작 로봇 Agent가 LLM(영상을 읽는 모델)에 붙이는 관측 영상.

영상은 의견의 근거를 넓히려는 것이다(상자가 눌렸는지, 다른 물건에 가렸는지, 테이프·라벨이 어디 있는지처럼
후보의 숫자에 없는 것). 후보 좌표나 집기 성공 여부를 영상으로 정하지 않는다(설계 7.13절, robot_prompts.py).

encode_image  sensor_msgs/Image → base64 JPEG 글. 너비를 줄여 요청을 작게 한다. 읽지 못하는 형식이면 None
LatestImage   마지막으로 받은 영상과 받은 때(단조 시계). 오래된 영상은 내주지 않는다
"""
import base64
import threading
import time

import numpy as np

try:
    import cv2
except ImportError:                                   # cv2가 없으면 영상 없이 글로만 묻는다
    cv2 = None

CHANNELS = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}


def to_bgr(msg):
    """sensor_msgs/Image → BGR(또는 회색) 배열. 모르는 형식이면 None."""
    channels = CHANNELS.get(msg.encoding)
    if channels is None or msg.height == 0 or msg.width == 0:
        return None
    row = msg.width * channels
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if msg.step < row or raw.size < msg.step * msg.height:
        return None
    pixels = raw[:msg.step * msg.height].reshape(msg.height, msg.step)[:, :row]
    pixels = pixels.reshape(msg.height, msg.width, channels) if channels > 1 else pixels.reshape(msg.height, msg.width)
    if msg.encoding == 'rgb8':
        return pixels[:, :, ::-1]
    if msg.encoding == 'rgba8':
        return pixels[:, :, 2::-1]
    if msg.encoding == 'bgra8':
        return pixels[:, :, :3]
    return pixels


def encode_image(msg, width=640, quality=85):
    """영상 메시지를 base64 JPEG 글로. 너비가 width보다 크면 비율을 지켜 줄인다. 실패하면 None."""
    if cv2 is None:
        return None
    image = to_bgr(msg)
    if image is None:
        return None
    if width and image.shape[1] > width:
        height = max(1, round(image.shape[0] * width / image.shape[1]))
        image = cv2.resize(np.ascontiguousarray(image), (int(width), height), interpolation=cv2.INTER_AREA)
    ok, data = cv2.imencode('.jpg', np.ascontiguousarray(image), [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    return base64.b64encode(data.tobytes()).decode('ascii') if ok else None


class LatestImage:
    """구독 콜백이 넣고 추론 스레드가 꺼낸다. 받은 지 max_age초가 지난 영상은 낡은 것으로 보고 내주지 않는다
    (카메라가 끊겼거나 팔이 관찰 자세를 떠났을 수 있다). 시각은 영상의 stamp가 아니라 받은 때의 단조 시계로 잰다:
    시뮬레이션 시계와 벽시계가 섞여도 같은 기준이다."""

    def __init__(self, max_age=2.0, clock=time.monotonic):
        self.max_age, self.clock = float(max_age), clock
        self.lock = threading.Lock()
        self.msg, self.received = None, None

    def put(self, msg):
        with self.lock:
            self.msg, self.received = msg, self.clock()

    def fresh(self):
        """낡지 않은 마지막 영상 메시지와 그 나이(초). 없으면 (None, 나이 또는 None)."""
        with self.lock:
            if self.msg is None:
                return None, None
            age = self.clock() - self.received
            return (self.msg if age <= self.max_age else None), age
