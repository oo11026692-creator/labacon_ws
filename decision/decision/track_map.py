"""국민대 미니 레이스 트랙(kookminminiracetrack)의 교차로 지도.

오른쪽 절반은 3x2 격자(田 자를 옆으로 늘린 모양)이고, 왼쪽 절반은 타원이다.
주행 영상을 위에서 내려다본 지도로 이어 붙여 도로 중심선 좌표를 읽었다 (MORAI 월드 좌표, m).

- 세로길 중심 x: 0.6, 6.4, 11.8, 18.9
- 가로길 중심 y: -4.8, 0.0, 4.7
- 위/아래 가로길은 x=0.6 서쪽으로 타원과 이어진다. 가운데 가로길(y=0)은 x=0.6 에서 끝난다.

교차로마다 열린 방향(동서남북)을 계산하고, 차가 다가가는 방향 기준으로 LEFT/STRAIGHT/RIGHT 로 바꾼다.
"""
import math

X_ROADS = (0.6, 6.4, 11.8, 18.9)
Y_ROADS = (-4.8, 0.0, 4.7)
DIRS = {'E': (1.0, 0.0), 'N': (0.0, 1.0), 'W': (-1.0, 0.0), 'S': (0.0, -1.0)}
HEADING = {'E': 0.0, 'N': 90.0, 'W': 180.0, 'S': -90.0}
LEFT_OF = {'E': 'N', 'N': 'W', 'W': 'S', 'S': 'E'}
RIGHT_OF = {v: k for k, v in LEFT_OF.items()}
BACK_OF = {'E': 'W', 'W': 'E', 'N': 'S', 'S': 'N'}


def snap_dir(heading_deg):
    """방향[deg] -> 가장 가까운 동서남북."""
    return min(HEADING, key=lambda d: abs((heading_deg - HEADING[d] + 180.0) % 360.0 - 180.0))


def exits(nx, ny):
    """교차로 (nx, ny) 에서 나갈 수 있는 방향들."""
    out = set()
    if nx < X_ROADS[-1]:
        out.add('E')
    if nx > X_ROADS[0] or ny != 0.0:          # 위/아래 길은 서쪽으로 타원과 이어진다
        out.add('W')
    if ny < Y_ROADS[-1]:
        out.add('N')
    if ny > Y_ROADS[0]:
        out.add('S')
    return out


def node_ahead(x, y, heading_deg, max_dist=5.0, lane_tol=1.0):
    """지금 달리는 도로에서 앞에 있는 가장 가까운 교차로. 반환 (nx, ny, 방향, 남은거리) 또는 None."""
    d = snap_dir(heading_deg)
    dx, dy = DIRS[d]
    best = None
    for nx in X_ROADS:
        for ny in Y_ROADS:
            along = (nx - x) * dx + (ny - y) * dy
            lateral = abs((nx - x) * -dy + (ny - y) * dx)
            if lateral < lane_tol and -0.5 < along < max_dist and (best is None or along < best[3]):
                best = (nx, ny, d, along)
    return best


def choices(nx, ny, approach):
    """approach(동서남북) 방향으로 들어온 차가 고를 수 있는 LEFT/STRAIGHT/RIGHT."""
    ex = exits(nx, ny) - {BACK_OF[approach]}
    names = {LEFT_OF[approach]: 'LEFT', approach: 'STRAIGHT', RIGHT_OF[approach]: 'RIGHT'}
    return [n for e, n in names.items() if e in ex]


def exit_dir(approach, choice):
    return {'LEFT': LEFT_OF[approach], 'RIGHT': RIGHT_OF[approach], 'STRAIGHT': approach}[choice]


def offset_from_road(x, y, nx, ny, d):
    """교차로 (nx,ny) 를 지나는 d 방향 도로 중심에서 차가 왼쪽으로 떨어진 거리 [m]."""
    dx, dy = DIRS[d]
    return (x - nx) * -dy + (y - ny) * dx


def along_to(x, y, nx, ny, d):
    dx, dy = DIRS[d]
    return (nx - x) * dx + (ny - y) * dy


def heading_of(d):
    return HEADING[d]


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def road_target(x, y, heading_deg, lookahead=1.2, max_off=1.0, max_skew=40.0):
    """격자 구간에서 지금 달리는 도로 중심선 위 lookahead 앞의 점. 격자 밖이거나 도로에서 벗어났으면 None."""
    if x < 0.0 or x > X_ROADS[-1] + 0.8 or abs(y) > Y_ROADS[-1] + 0.9:
        return None
    d = snap_dir(heading_deg)
    if abs(wrap_deg(heading_deg - HEADING[d])) > max_skew:
        return None
    dx, dy = DIRS[d]
    if d in 'EW':
        line = min(Y_ROADS, key=lambda v: abs(v - y))
        if abs(y - line) > max_off:
            return None
        return x + dx * lookahead, line
    line = min(X_ROADS, key=lambda v: abs(v - x))
    if abs(x - line) > max_off:
        return None
    return line, y + dy * lookahead
