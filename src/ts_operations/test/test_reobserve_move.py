"""재관측 이동(설계 9.7절)의 새 정차 자리 계산(site.reobserve_park) 단위 시험."""
import math

from ts_operations.site import reobserve_park, to_base


def close(a, b, tol=1e-9):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def test_short_stop_along_heading_moves_forward_back_to_nominal():
    # 정차 자리(방향 π)에서 0.15 m 덜 들어가 섰다: 상자가 예상보다 0.15 m 앞(+x)에 보인다
    nominal = (-8.53, -1.60, math.pi)
    actual = (nominal[0] - 0.15 * math.cos(math.pi), nominal[1] - 0.15 * math.sin(math.pi))
    expected = (0.70, 0.0, 0.31)
    detected = (0.85, 0.0)
    park, target, shift = reobserve_park(actual, nominal[2], detected, expected)
    assert abs(shift - 0.15) < 1e-9
    assert close(park, nominal)                         # 원래 자리로 돌아간다
    assert close(target, expected)                      # 새 자리에서는 상자가 예상 지점에 있다


def test_lateral_offset_and_yaw():
    yaw = math.radians(30)
    pose = (1.0, 2.0)
    expected = (0.6, 0.0, 0.3)
    detected = (0.62, -0.12)
    park, target, shift = reobserve_park(pose, yaw, detected, expected)
    assert abs(shift - math.hypot(0.02, -0.12)) < 1e-9
    assert park[2] == yaw
    # 물체의 지도 위치를 새 자리 기준으로 보면 예상 지점이다
    world = (pose[0] + math.cos(yaw) * detected[0] - math.sin(yaw) * detected[1],
             pose[1] + math.sin(yaw) * detected[0] + math.cos(yaw) * detected[1])
    assert close(to_base(world, park), expected[:2], 1e-9)
    assert close(target, expected, 1e-9)


def test_no_offset_no_move():
    park, target, shift = reobserve_park((3.0, 4.0), 1.0, (0.7, 0.1), (0.7, 0.1, 0.3))
    assert shift == 0.0 and close(park, (3.0, 4.0, 1.0)) and close(target, (0.7, 0.1, 0.3))
