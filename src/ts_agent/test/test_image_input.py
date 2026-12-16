"""관측 영상을 LLM 요청에 붙이는 부분(image_input.py)의 단위 시험. ROS 없이 돈다."""
import base64
from types import SimpleNamespace

import numpy as np
import pytest

from ts_agent.image_input import LatestImage, encode_image, to_bgr

cv2 = pytest.importorskip('cv2')


def image(encoding='rgb8', width=4, height=2, pad=0, channels=3):
    step = width * channels + pad
    data = np.zeros((height, step), dtype=np.uint8)
    data[:, :width * channels] = np.tile(np.arange(channels, dtype=np.uint8) + 10, width)
    return SimpleNamespace(encoding=encoding, width=width, height=height, step=step, data=data.tobytes())


def test_rgb_is_turned_to_bgr_and_row_padding_is_dropped():
    out = to_bgr(image(pad=2))
    assert out.shape == (2, 4, 3) and list(out[0, 0]) == [12, 11, 10]
    assert list(to_bgr(image('bgr8'))[0, 0]) == [10, 11, 12]
    assert list(to_bgr(image('rgba8', channels=4))[0, 0]) == [12, 11, 10]


@pytest.mark.parametrize('msg', [image('32FC1'), image(width=0), SimpleNamespace(encoding='rgb8', width=4, height=2, step=12, data=b'')])
def test_unreadable_images_give_none(msg):
    assert to_bgr(msg) is None and encode_image(msg) is None


def test_encode_shrinks_to_width_and_gives_jpeg():
    data = encode_image(image(width=1280, height=720), width=640)
    decoded = cv2.imdecode(np.frombuffer(base64.b64decode(data), np.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (360, 640, 3)


def test_old_image_is_not_handed_out():
    now = [100.0]
    latest = LatestImage(max_age=2.0, clock=lambda: now[0])
    assert latest.fresh() == (None, None)
    msg = image()
    latest.put(msg)
    now[0] = 101.5
    assert latest.fresh() == (msg, 1.5)
    now[0] = 103.0
    assert latest.fresh() == (None, 3.0)
