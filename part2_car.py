"""
part2_car.py  [구현 과제]  Part 2. Simple car: C-space (x, y, θ) 와 '순진한' 26-neighbor A*

실행 예
  python3 part2_car.py                    # 기본 설정으로 계획 + 그림 + 실행 불가능 구간 분석
  python3 part2_car.py --delta 0.25 --ntheta 36 --rho 0.5 --save results/part2.png
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'common'))
sys.path.insert(0, HERE)

import numpy as np  # noqa: E402
from cspace_common import transform  # noqa: E402
from hw_maps import WS, P2_CAR, P2_OBSTACLES, P2_START, P2_GOAL, P2_RMIN  # noqa: E402
from astar import astar  # noqa: E402
from part1_triangle import build_cspace_grid, point_to_cell, cell_center  # noqa: E402  (Part 1 코드 재사용)


def wrap(a):
    """각도를 [-π, π) 로"""
    return (a + math.pi) % (2 * math.pi) - math.pi


def theta_of(k, n_theta):
    """heading bin k 의 대표 각도: θ_k = -π + k·Δθ"""
    return -math.pi + k * 2 * math.pi / n_theta


def theta_to_bin(th, n_theta):
    return int(round((wrap(th) + math.pi) / (2 * math.pi / n_theta))) % n_theta


# ---------------------------------------------------------------------------
# 2-1  3-D C-space grid
# ---------------------------------------------------------------------------
def build_cspace_grid_3d(car, obstacles, ws, delta, n_theta):
    """
    occ[i, j, k] : 기준점 셀 (i, j), heading bin k (θ_k = theta_of(k)) 에서 충돌이면 True
    각 θ_k 단면은 Part 1 의 build_cspace_grid(car, obstacles, ws, delta, θ_k) 와 같다.
    (단순화: bin 안에서 θ 가 변하는 것은 무시하고 대표 각도 θ_k 하나로 계산)
    반환: occ (nx, ny, n_theta) bool
    """
    # TODO: 구현하세요
    xmin, xmax, ymin, ymax = (ws)

    nx = int(round((xmax - xmin) / delta))
    ny = int(round((ymax - ymin) / delta))

    occ = np.zeros((nx, ny, n_theta), dtype = bool)
    for k in range(n_theta):
        a, _, _ = build_cspace_grid(car, obstacles, ws, delta, theta_of(k, n_theta))
        occ[:, :, k] = a
    return occ
    #raise NotImplementedError('TODO')


# ---------------------------------------------------------------------------
# 2-2  26-neighbor A*
# ---------------------------------------------------------------------------
def make_neighbors_26(occ, delta, n_theta, rho):
    """
    (di, dj, dk) ∈ {-1, 0, 1}³ \\ {(0,0,0)} 로 이동 (26개)
      - k 는 원형: k = n_theta - 1 다음은 0 (θ 가 ±π 에서 이어짐)
      - 비용: √((di·Δ)² + (dj·Δ)² + (ρ·dk·Δθ)²),  Δθ = 2π / n_theta
      - 격자 밖 / occupied 로는 이동 불가
    """
    nx, ny, _ = occ.shape
    dth = 2 * math.pi / n_theta
    # TODO: 구현하세요
    
    def neighbors(u):
        ls = []
        for di in [-1, 0, 1]:
            for dj in [-1, 0, 1]:
                for dk in [-1, 0, 1]:
                    if di == 0 and dj == 0 and dk == 0: continue
                    v = (u[0]+di, u[1]+dj, (u[2]+dk)%n_theta)
                    if 0 <=v[0]<nx and 0<=v[1]<ny:
                        if occ[v]: continue
                        ls.append((v, math.sqrt((di*delta)**2 + (dj*delta)**2 + (rho*dk*dth)**2)))
        return ls
    
    return neighbors
    #raise NotImplementedError('TODO')


def make_heuristic_3d(goal, delta, n_theta, rho):
    """같은 거리 척도의 직선 거리 (θ 는 짧은 쪽으로 감은 차이) -> admissible"""
    # TODO: 구현하세요

    def heuristic(u):
        d = abs(u[2]-goal[2])
        d_theta = min(d, n_theta-d)

        return math.sqrt(((u[0]-goal[0])*delta)**2+((u[1]-goal[1])*delta)**2+(rho*d_theta*2*math.pi/n_theta)**2)
    return heuristic
    #raise NotImplementedError('TODO')


# ---------------------------------------------------------------------------
# Q2-1  자동차가 따라갈 수 없는 구간 찾기
# ---------------------------------------------------------------------------
def analyze_feasibility(states, rmin, lateral_tol_deg):
    """
    states : [(x, y, θ), ...] 경로 (연속 좌표)
    각 step 을 아래 중 하나로 분류해 리스트로 반환
      'in-place'  : 위치는 그대로, θ 만 변함 (제자리 회전)
      'lateral'   : 이동 방향이 차체 방향(전진 또는 후진)과 lateral_tol_deg 보다 크게 어긋남 (옆으로 미끄러짐)
      'too-sharp' : 곡률 |Δθ| / 이동거리 > 1 / rmin (최소 회전 반경보다 급한 회전)
      'lateral+too-sharp' : 위 두 가지를 동시에 위반
      'ok'        : 그 외
    힌트: step 의 대표 heading 은 두 상태 θ 의 평균(원형 평균)을 사용
    """
    # TODO: 구현하세요
    
    ls = []
    for a, b in zip(states, states[1:]):
        lateral = False
        too_sharp = False

        dtheta = wrap(b[2] - a[2])
        theta_avg = wrap(a[2] + dtheta / 2)
        dx = b[0] - a[0]
        dy = b[1] - a[1]

        move_theta = math.atan2(dy, dx)
        e_forward = abs(wrap(move_theta - theta_avg))
        e_backward = abs(wrap(move_theta - theta_avg - math.pi))

        e = min(e_forward, e_backward)

        ds = math.hypot(dx, dy)

        if ds < 1e-9:
            if abs(dtheta) > 1e-9:
                ls.append('in-place')
            else:
                ls.append('ok')
            continue
        lateral = e > math.radians(lateral_tol_deg)

        ds = math.hypot(dx, dy)
        too_sharp = abs(dtheta) / ds > 1 / rmin

        if (lateral and too_sharp): 
            ls.append('lateral+too-sharp')
            continue

        if lateral and not too_sharp:
            ls.append('lateral')
            continue
        elif not lateral and too_sharp:
            ls.append('too-sharp')
        else: 
            ls.append('ok')

    return ls
        
    #raise NotImplementedError('TODO')


# ---------------------------------------------------------------------------
# 실행 / 시각화 (제공)
# ---------------------------------------------------------------------------
def plan(delta=0.25, n_theta=36, rho=0.5):
    occ = build_cspace_grid_3d(P2_CAR, P2_OBSTACLES, WS, delta, n_theta)
    s = (*point_to_cell(P2_START[:2], WS, delta), theta_to_bin(P2_START[2], n_theta))
    g = (*point_to_cell(P2_GOAL[:2], WS, delta), theta_to_bin(P2_GOAL[2], n_theta))
    if occ[s] or occ[g]:
        raise RuntimeError('start or goal cell is occupied: %s %s' % (occ[s], occ[g]))
    res = astar(s, g, make_neighbors_26(occ, delta, n_theta, rho), make_heuristic_3d(g, delta, n_theta, rho))
    res['occ'] = occ
    if res['path'] is not None:
        res['states'] = [(*cell_center(c[:2], WS, delta), theta_of(c[2], n_theta)) for c in res['path']]
    return res


def draw(res, labels, fname=None):
    import matplotlib
    if fname:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    from matplotlib.lines import Line2D
    fig, ax = plt.subplots(figsize=(8.5, 8))
    ax.add_patch(Rectangle((WS[0], WS[2]), WS[1] - WS[0], WS[3] - WS[2], fill=False, lw=2))
    for o in P2_OBSTACLES:
        ax.add_patch(Polygon(o, fc='0.6', ec='k'))
    S = res['states']
    col = {'ok': 'tab:blue', 'lateral': 'tab:red', 'too-sharp': 'purple', 'lateral+too-sharp': 'black',
           'in-place': 'darkorange'}
    for (a, b), lab in zip(zip(S, S[1:]), labels):
        ax.plot([a[0], b[0]], [a[1], b[1]], '-', color=col[lab], lw=3)
    for st in S[::max(1, len(S) // 25)] + [S[-1]]:
        ax.add_patch(Polygon(transform(P2_CAR, st), fill=False, ec='0.3', lw=0.8))
        ax.arrow(st[0], st[1], 0.35 * math.cos(st[2]), 0.35 * math.sin(st[2]), head_width=0.1, color='k')
    ax.plot(*P2_START[:2], 'go', ms=9); ax.plot(*P2_GOAL[:2], 'r*', ms=14)
    ax.legend(handles=[Line2D([], [], color=c, lw=3, label=k) for k, c in col.items()], loc='lower right')
    cnt = {k: labels.count(k) for k in col}
    ax.set_title('Part 2: naive 26-neighbor A* (collision-free)\n' +
                 ', '.join('%s %d' % (k, v) for k, v in cnt.items()) + '  of %d steps' % len(labels))
    ax.set_xlim(WS[0] - 0.5, WS[1] + 0.5); ax.set_ylim(WS[2] - 0.5, WS[3] + 0.5); ax.set_aspect('equal')
    plt.tight_layout()
    if fname:
        fig.savefig(fname, dpi=120)
    else:
        plt.show()


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--delta', type=float, default=0.25)
    ap.add_argument('--ntheta', type=int, default=36)
    ap.add_argument('--rho', type=float, default=0.5, help='각도 1 rad 를 몇 m 로 볼지 (비용 가중치)')
    ap.add_argument('--tol', type=float, default=30.0, help='lateral 판정 허용각 [deg]')
    ap.add_argument('--save', default=None)
    a = ap.parse_args()
    r = plan(a.delta, a.ntheta, a.rho)
    if r['path'] is None:
        print('no path'); sys.exit(0)
    labels = analyze_feasibility(r['states'], P2_RMIN, a.tol)
    print('cost %.3f | steps %d | expanded %d | peak %d | %.2fs' % (r['cost'], len(labels), r['expanded'], r['peak_mem'], r['time']))
    print({k: labels.count(k) for k in ('ok', 'lateral', 'too-sharp', 'lateral+too-sharp', 'in-place')})
    if a.save:
        os.makedirs(os.path.dirname(os.path.abspath(a.save)), exist_ok=True)
    draw(r, labels, a.save)
