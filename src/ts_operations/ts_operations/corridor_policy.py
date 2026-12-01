"""통로 고르기: 빈 통로를 요청한 로봇들에게 나눠 준다. ROS에 기대지 않는다(단위 시험 대상).

비용 = 로봇의 지금 y와 통로 y의 차이(덜 돌아가는 쪽) + 통로 가중치 × WEIGHT_M.
가중치는 운영자가 정한다(0~WEIGHT_MAX). WEIGHT_MAX면 폐쇄: 고르지 않는다.
"""
WEIGHT_MAX = 100.0          # 이 값이면 폐쇄
WEIGHT_M = 0.2              # 가중치 1당 더하는 비용(m). 50이면 10 m 돌아가는 것과 같다(통로 간격 4.45 m)


def clamp_weight(weight):
    """0~WEIGHT_MAX로 자른다. 숫자가 아니면 ValueError."""
    w = float(weight)
    if w != w:                              # NaN
        raise ValueError('가중치가 숫자가 아니다')
    return min(WEIGHT_MAX, max(0.0, w))


def is_closed(weight):
    return weight >= WEIGHT_MAX


def combinations(items, count):
    """items에서 순서를 지켜 count개를 고르는 모든 경우."""
    if count == 0:
        yield ()
        return
    for i, item in enumerate(items):
        for rest in combinations(items[i + 1:], count - 1):
            yield (item,) + rest


def choose(requests, free, corridor_y, weights):
    """requests: [(로봇, 지금의 y)], free: 빈 통로 ID들, corridor_y: {통로: y}, weights: {통로: 가중치}.
    결과: [(통로, 로봇)]. 폐쇄 통로는 고르지 않는다. 쓸 수 있는 통로가 요청보다 적으면 있는 만큼만 준다
    (어느 로봇에게 줄지도 비용이 가장 작은 조합으로 고른다). 요청과 통로를 모두 y 순서로 맞춰 경로가 엇갈리지 않게 한다."""
    requests = sorted(requests, key=lambda r: r[1])
    usable = sorted((c for c in free if not is_closed(weights.get(c, 0.0))), key=lambda c: corridor_y[c])
    count = min(len(usable), len(requests))
    if count == 0:
        return []
    best, best_cost = None, None
    for chosen in combinations(requests, count):
        for combo in combinations(usable, count):
            cost = sum(abs(corridor_y[cid] - y) + weights.get(cid, 0.0) * WEIGHT_M for cid, (_, y) in zip(combo, chosen))
            if best is None or cost < best_cost:
                best, best_cost = [(cid, robot) for cid, (robot, _) in zip(combo, chosen)], cost
    return best
