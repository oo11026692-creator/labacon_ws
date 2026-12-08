#!/usr/bin/env python3
"""영상 처리 함수: 차선(흰색/노란색) 찾기와 앞으로 갈 수 있는 거리 계산 (ROS 와 무관)."""
import cv2
import numpy as np

# 카메라 모델 (MORAI 센서 설정: FOV 90°, 640x480 -> fx=320, 높이 1.0m, 수평)
FX, CX, CY, CAM_HEIGHT = 320.0, 320.0, 240.0, 1.0
SCAN_X = (1.6, 2.0, 2.5, 3.0, 3.8)   # 차선을 찾을 전방 거리 [m], 가까운 것부터
TARGET_X = 2.5                        # 조향 목표로 삼을 거리 [m]


def lane_mask(bgr):
    """흰색(크림색 포함) 또는 노란색 픽셀."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, 120), (180, 100, 255))
    yellow = cv2.inRange(hsv, (15, 80, 100), (40, 255, 255))
    return white | yellow


def row_lines(mask_row, value_row, x_m, road_v=90, gap=6):
    """한 줄에서 '어두운 도로 위의 얇은 밝은 선'만 골라 좌우 위치[m, 오른쪽+]를 낸다."""
    idx = np.flatnonzero(mask_row)
    if idx.size == 0:
        return []
    w = mask_row.size
    out = []
    for run in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
        lo, hi = run[0] - gap, run[-1] + gap
        if run.size < 2 or run.size > 60 or lo < 0 or hi >= w:
            continue
        # 선 양옆이 모두 아스팔트(어두움)여야 한다 -> 철망, 연석, 구름 등을 거른다
        if value_row[lo] > road_v or value_row[hi] > road_v:
            continue
        out.append((((run[0] + run[-1]) / 2.0) - CX) * x_m / FX)
    return out


def pick_center(lines, predicted, lane_width):
    """선 위치들 중에서 예측 중심에 가장 가까운 차로의 중심. 없으면 None."""
    pairs = [(a + b) / 2.0 for a, b in zip(lines, lines[1:])
             if 0.6 * lane_width <= b - a <= 1.6 * lane_width]
    if pairs:
        return min(pairs, key=lambda c: abs(c - predicted))
    # 선이 하나만 보이면 차로 폭의 절반만큼 안쪽
    singles = [y + lane_width / 2.0 if y < predicted else y - lane_width / 2.0 for y in lines]
    return min(singles, key=lambda c: abs(c - predicted)) if singles else None


def find_lane(bgr, lane_width=1.0, predicted=0.0, max_jump=0.7):
    """반환: (valid, target_x[m], target_y[m, 오른쪽+], 가까운 줄의 중심, 표시용 점)"""
    mask = lane_mask(bgr)
    value = bgr.max(axis=2)
    found, points = [], []
    guess = predicted
    for x_m in SCAN_X:
        v = int(round(CY + FX * CAM_HEIGHT / x_m))
        lines = sorted(row_lines(mask[v], value[v], x_m))
        center = pick_center(lines, guess, lane_width)
        points += [(int(CX + y * FX / x_m), v) for y in lines]
        # 처음 잡을 때는 멀리 있는 차로도 허용, 그 뒤로는 갑자기 옆 차로로 튀지 않게 제한
        if center is None or (found and abs(center - guess) > max_jump):
            continue
        found.append((x_m, center))
        guess = center
    if len(found) < 2:
        return False, 0.0, 0.0, predicted, points
    tx, ty = min(found, key=lambda f: abs(f[0] - TARGET_X))
    points += [(int(CX + y * FX / x), int(CY + FX * CAM_HEIGHT / x)) for x, y in found]
    return True, tx, ty, found[0][1], points


def road_mask(bgr):
    """달릴 수 있는 곳 = 어두운 아스팔트 (+ 그 안의 가는 차선). 잔디, 콘크리트, 벽은 제외."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    dark = cv2.inRange(hsv, (0, 0, 0), (180, 255, 80))
    green = cv2.inRange(hsv, (30, 90, 20), (90, 255, 255))
    road = cv2.bitwise_and(dark, cv2.bitwise_not(green))
    # 아스팔트 사이의 가는 차선만 메운다. 넓게 밝은 곳(콘크리트, 펜스 너머)은 메워지지 않는다.
    return cv2.morphologyEx(road, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (17, 17)))


def free_distance(road, lateral_m, half_width=0.35, max_x=10.0, curve=0.0):
    """차 중심에서 lateral_m(오른쪽+) 떨어진 폭 2*half_width 통로가 도로로 이어지는 거리 [m].

    curve 를 주면 통로가 lateral_m + curve*x^2 로 휜다 (커브를 벽으로 착각하지 않게).
    """
    h, w = road.shape
    free = FX * CAM_HEIGHT / (h - 1 - CY)          # 화면 맨 아래가 보는 거리
    blocked_rows = 0
    for v in range(h - 1, int(CY + FX * CAM_HEIGHT / max_x) - 1, -1):
        x = FX * CAM_HEIGHT / (v - CY)
        center = lateral_m + curve * x * x
        lo = int(np.clip(CX + (center - half_width) * FX / x, 0, w - 1))
        hi = int(np.clip(CX + (center + half_width) * FX / x, lo + 1, w))
        if np.count_nonzero(road[v, lo:hi]) < 0.6 * (hi - lo):
            blocked_rows += 1
            if blocked_rows >= 3:                  # 점 하나짜리 잡음은 무시
                return free
        else:
            blocked_rows, free = 0, x
    return max_x


def stop_line_distance(bgr, half_width=0.28, min_x=1.6, max_x=5.0, fill=0.85,
                       offsets=(0.0, -0.3, 0.3, -0.55, 0.55), max_thick=0.6):
    """앞의 차로를 가로지르는 선(정지선 = 갈림길 앞)까지의 거리 [m]. 없으면 -1.

    '가로로 꽉 찬 줄이 얇은 띠를 이루고, 그 위아래는 다시 비어 있는 것'만 정지선으로 본다.
    (비스듬한 차선이나 여러 선이 모이는 먼 곳을 걸러낸다)
    """
    mask = lane_mask(bgr) > 0
    h, w = mask.shape
    v_near = min(h - 1, int(CY + FX * CAM_HEIGHT / min_x))
    v_far = int(CY + FX * CAM_HEIGHT / max_x)
    best = -1.0
    for o in offsets:
        ratio = []
        for v in range(v_near, v_far - 16, -1):
            x = FX * CAM_HEIGHT / (v - CY)
            lo = max(0, int(CX + (o - half_width) * FX / x))
            hi = min(w, int(CX + (o + half_width) * FX / x))
            ratio.append(mask[v, lo:hi].mean() if hi > lo else 0.0)
        full = [r > fill for r in ratio]
        i = 1
        while i < len(full) and v_near - i >= v_far:
            if not full[i] or full[i - 1]:
                i += 1
                continue
            j = i
            while j + 1 < len(full) and full[j + 1]:
                j += 1
            x = FX * CAM_HEIGHT / (v_near - i - CY)
            thick_px = j - i + 1
            below, above = ratio[max(0, i - 8):max(0, i - 3)], ratio[j + 4:j + 9]
            clear = below and above and min(below) < 0.45 and min(above) < 0.45
            if 2 <= thick_px <= FX * CAM_HEIGHT * max_thick / (x * x) + 3 and clear:
                best = float(x) if best < 0 else min(best, float(x))
                break
            i = j + 1
    return best


def arc_free(road, max_k=0.22, n=11):
    """차가 꺾어서 갈 수 있는 곡선 통로(y = k*x^2) 중 가장 멀리 이어지는 것. 반환 (거리 [m], k).

    커브 앞에서 '정면이 막혔다'고 착각해 서지 않게 하고, 차선이 안 보일 때 갈 방향(k)을 알려준다.
    거리가 거의 같으면 덜 꺾는 쪽을 고른다. k > 0 이면 오른쪽으로 휘는 길.
    """
    ks = np.linspace(-max_k, max_k, n)
    dist = np.array([free_distance(road, 0.0, curve=k) for k in ks])
    near_best = np.flatnonzero(dist >= dist.max() - 0.3)
    i = near_best[np.argmin(np.abs(ks[near_best]))]
    return float(dist[i]), float(ks[i])


def branch_open(road, side, fill=0.55):
    """갈림길에서 side(LEFT/STRAIGHT/RIGHT) 방향에 도로가 있는지 (지면 영역 중 도로 비율로 판단)."""
    h, w = road.shape
    xs, ys = {'LEFT': ((2.2, 4.5), (-3.5, -1.6)), 'STRAIGHT': ((5.0, 8.0), (-0.4, 0.4)),
              'RIGHT': ((2.2, 4.5), (1.6, 3.5))}[side]
    hit = total = 0
    for x in np.linspace(xs[0], xs[1], 8):
        v = int(round(CY + FX * CAM_HEIGHT / x))
        for y in np.linspace(ys[0], ys[1], 8):
            u = int(round(CX + y * FX / x))
            if 0 <= u < w and 0 <= v < h:
                total += 1
                hit += road[v, u] > 0
    return total >= 10 and hit >= fill * total


def side_road(road, side, xs=(1.6, 3.5), ys=(0.8, 3.0)):
    """차 앞 왼쪽(side=-1) / 오른쪽(+1) 지면 중 도로 비율 (0~1). 모서리에서 도로가 이어지는 쪽 찾기용."""
    h, w = road.shape
    hit = total = 0
    for x in np.linspace(xs[0], xs[1], 8):
        v = int(round(CY + FX * CAM_HEIGHT / x))
        for y in np.linspace(ys[0], ys[1], 8):
            u = int(round(CX + side * y * FX / x))
            if 0 <= u < w and 0 <= v < h:
                total += 1
                hit += road[v, u] > 0
    return hit / total if total else 0.0
