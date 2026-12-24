"""
part1_triangle.py  [구현 과제]  Part 1. 삼각형 로봇: C-space 와 holonomic A*

실행 예
  python3 part1_triangle.py --demo                       # gap 1.0, Δ 0.1 한 번 실행 + 그림
  python3 part1_triangle.py --demo --gap 0.8 --delta 0.25 --conn 4
  python3 part1_triangle.py --experiment                 # 1-3 실험 전체 (results/ 에 csv, png 저장)
"""
import argparse
import csv
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'common'))
sys.path.insert(0, HERE)

import numpy as np  # noqa: E402
from cspace_common import minkowski_cobs, workspace_cspace_bounds, collide_translated, transform  # noqa: E402
from hw_maps import WS, P1_ROBOT, P1_THETA, P1_START, P1_GOAL, p1_obstacles  # noqa: E402
from vis_graph import shortest_path_length  # noqa: E402
from astar import astar  # noqa: E402

RESULTS = os.path.join(HERE, 'results')
EPS = 1e-6


# ---------------------------------------------------------------------------
# 1-1  C-space occupancy grid
# ---------------------------------------------------------------------------
def build_cspace_grid(robot, obstacles, ws, delta, theta=0.0):
    """
    기준점 (x, y) 에 대한 occupancy grid 를 만든다.
      - 격자는 workspace ws = (xmin, xmax, ymin, ymax) 를 덮는다. 셀 (i, j) 의 범위:
            x ∈ [xmin + iΔ, xmin + (i+1)Δ],  y ∈ [ymin + jΔ, ymin + (j+1)Δ]
      - 보수적 표시: 셀의 '일부라도' 아래 둘 중 하나에 해당하면 occupied(True)
            (a) C-obstacle  (−A(θ)) ⊕ B  와 겹침
            (b) 로봇 전체가 workspace 안에 있도록 하는 기준점 범위(workspace_cspace_bounds) 밖으로 벗어남
        경계에 '닿기만' 하는 것은 겹침으로 보지 않는다. 부동소수점 오차로 결과가 흔들리지 않도록
        셀을 EPS 만큼 줄여서 검사하세요.
    반환: occ (nx, ny) bool 배열, cobs (C-obstacle 다각형 리스트), box (기준점 범위)

    힌트: minkowski_cobs(), workspace_cspace_bounds(), collide_translated() 를 사용하세요.
          collide_translated(cell, 0.0, cobs, Q) 는 '셀 모양 cell 을 Q 위치들에 놓았을 때' cobs 와 겹치는지 계산합니다.
    """
    xmin, xmax, ymin, ymax = (ws)

    nx = int(round((xmax - xmin) / delta))
    ny = int(round((ymax - ymin) / delta))
    cobs = [minkowski_cobs(robot, o, theta) for o in obstacles]
    box = workspace_cspace_bounds(robot, theta, ws)
    # TODO: 구현하세요
    
    Q = np.array([[0.0, 0.0]])
    occ = np.zeros((nx, ny), dtype = bool)
    for i in range(nx):
        for j in range(ny):
            x1, x2 = xmin + delta * i + EPS, xmin + delta * (i+1) - EPS
            y1, y2 = ymin + delta * j + EPS, ymin + delta * (j+1) - EPS
            cell = [
                (x1, y1),
                (x2, y1),
                (x2, y2),
                (x1, y2)
            ]
            cell = np.array(cell)
            for obs in cobs:
                if collide_translated(cell, 0.0, obs, Q): 
                    occ[i][j] = True 
                    break
            if x1 < box[0] or box[1] < x2: occ[i][j] = True
            if y1 < box[2] or box[3] < y2: occ[i][j] = True

    ##raise NotImplementedError('TODO')
    return occ, cobs, box


def point_to_cell(p, ws, delta):
    return (int((p[0] - ws[0]) // delta), int((p[1] - ws[2]) // delta))


def cell_center(c, ws, delta):
    return (ws[0] + (c[0] + 0.5) * delta, ws[2] + (c[1] + 0.5) * delta)


# ---------------------------------------------------------------------------
# 1-2  A* 이웃 / heuristic
# ---------------------------------------------------------------------------
def make_neighbors(occ, delta, conn=8):
    """
    conn = 4 : 상하좌우 (비용 Δ),  conn = 8 : 대각선 포함 (대각선 비용 √2·Δ)
    격자 밖 / occupied 셀로는 이동할 수 없다.
    반환: neighbors(u) 함수  ->  [(v, cost), ...]
    """
    nx, ny = occ.shape
    # TODO: 구현하세요

    def neighbors(u):
        ls = []
        add = [(-1, 0), (0, -1), (1, 0), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]
        x = 4
        if conn == 8: x = 8

        for i in range(x):
            v = (u[0] + add[i][0], u[1] + add[i][1])
            if 0 <= v[0] < nx and 0 <= v[1] < ny:
                if occ[v]: continue
                if i > 3: 
                    ls.append((v, math.sqrt(2) * delta)) 
                    continue
                ls.append((v, delta))
        return ls
    
    return neighbors
    #raise NotImplementedError('TODO')


def make_heuristic(goal_cell, delta):
    """셀 중심 사이의 유클리드 거리 (4-/8-이웃 모두에서 admissible)"""
    # TODO: 구현하세요
    def heuristic(u):
        return delta * math.sqrt((u[0] - goal_cell[0]) ** 2 + (u[1] - goal_cell[1]) ** 2)

    return heuristic
    #raise NotImplementedError('TODO')


# ---------------------------------------------------------------------------
# 한 번 실행 (제공)
# ---------------------------------------------------------------------------
def plan(gap_w, delta, conn=8):
    obstacles = p1_obstacles(gap_w)
    occ, cobs, box = build_cspace_grid(P1_ROBOT, obstacles, WS, delta, P1_THETA)
    s, g = point_to_cell(P1_START, WS, delta), point_to_cell(P1_GOAL, WS, delta)
    if occ[s] or occ[g]:
        res = dict(path=None, cost=math.inf, expanded=0, peak_mem=0, time=0.0, note='start/goal cell occupied')
    else:
        res = astar(s, g, make_neighbors(occ, delta, conn), make_heuristic(g, delta))
    # workspace 에서의 경로 길이: start -> 셀 중심들 -> goal
    if res['path'] is not None:
        pts = [P1_START] + [cell_center(c, WS, delta) for c in res['path'][1:-1]] + [P1_GOAL]
        res['length'] = float(sum(math.dist(a, b) for a, b in zip(pts, pts[1:])))
        res['points'] = pts
    else:
        res['length'] = math.inf
    true_len, true_path = shortest_path_length(P1_START, P1_GOAL, cobs, box)
    res.update(true_length=true_len, true_path=true_path, occ=occ, cobs=cobs, box=box, obstacles=obstacles)
    return res


def draw(res, gap_w, delta, conn, fname=None):
    import matplotlib
    if fname:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    fig, (aw, ac) = plt.subplots(1, 2, figsize=(13, 6.3))
    for o in res['obstacles']:
        aw.add_patch(Polygon(o, fc='0.6', ec='k'))
    aw.add_patch(Rectangle((WS[0], WS[2]), WS[1] - WS[0], WS[3] - WS[2], fill=False, lw=2))
    occ = res['occ']
    ac.imshow(occ.T, origin='lower', extent=[WS[0], WS[1], WS[2], WS[3]], cmap='Greys', alpha=0.6)
    for c in res['cobs']:
        ac.add_patch(Polygon(c, fill=False, ec='magenta', lw=1.5))
    if res['true_path'] is not None:
        tp = np.array(res['true_path'])
        ac.plot(tp[:, 0], tp[:, 1], 'g--', lw=1.5, label='true shortest (visibility graph)')
    if res['path'] is not None:
        P = np.array(res['points'])
        for ax in (aw, ac):
            ax.plot(P[:, 0], P[:, 1], 'b-', lw=2, label='A* path')
        for p in P[::max(1, len(P) // 12)]:
            aw.add_patch(Polygon(transform(P1_ROBOT, (p[0], p[1], P1_THETA)), fc='tab:blue', alpha=0.3, ec='k'))
    for ax in (aw, ac):
        ax.plot(*P1_START, 'go', ms=8); ax.plot(*P1_GOAL, 'r*', ms=12)
        ax.set_xlim(WS[0] - 0.5, WS[1] + 0.5); ax.set_ylim(WS[2] - 0.5, WS[3] + 0.5); ax.set_aspect('equal')
    aw.set_title('Workspace (gap w = %.2f)' % gap_w)
    ac.set_title('C-space grid Δ=%.3f, %d-neighbor: %s' % (delta, conn,
                 'cost %.2f, expanded %d' % (res['cost'], res['expanded']) if res['path'] else 'NO PATH'))
    ac.legend(loc='lower right', fontsize=8)
    plt.tight_layout()
    if fname:
        fig.savefig(fname, dpi=120)
    else:
        plt.show()


# ---------------------------------------------------------------------------
# 1-3  narrow passage 실험
# ---------------------------------------------------------------------------
GAPS = [1.4, 1.0, 0.9, 0.8, 0.7, 0.65]
DELTAS = [0.5, 0.25, 0.1, 0.05]


def experiment():
    """
    모든 (gap, Δ, connectivity) 조합에 대해 plan() 을 실행하고
    results/part1_results.csv 와 그래프(results/part1_*.png)를 저장한다.
    csv 열: gap, delta, conn, success, cost, length, true_length, length_ratio, expanded, peak_mem, time
    그래프: (1) 성공/실패 표 (gap × Δ),  (2) Δ 에 따른 확장 노드 수·시간 (log 축),  (3) length / true_length
    """
    os.makedirs(RESULTS, exist_ok=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows = []
    # 각 조합마다 plan() 을 실행하고, 위 csv 열 이름을 key 로 하는 dict 를 rows 에 추가하세요.
    # TODO: 구현하세요

    conn = [4, 8]
    for i in GAPS:
        for j in DELTAS:
            for c in conn:
                res = plan(i, j, c)

                success = res["path"] is not None

                if success and math.isfinite(res["true_length"]) and res["true_length"] > 0:
                    length_ratio = res["length"] / res["true_length"]
                else:
                    length_ratio = math.nan

                rows.append({
                    "gap": i,
                    "delta": j,
                    "conn": c,
                    "success": success,
                    "cost": res["cost"],
                    "length": res["length"],
                    "true_length": res["true_length"],
                    "length_ratio": length_ratio,
                    "expanded": res["expanded"],
                    "peak_mem": res["peak_mem"],
                    "time": res["time"]
                })
                



    #raise NotImplementedError('TODO')
    with open(os.path.join(RESULTS, 'part1_results.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)

    # (1) 성공/실패 표 (8-neighbor)
    fig, ax = plt.subplots(figsize=(6.5, 4.2))
    M = np.array([[next(r['success'] for r in rows if r['conn'] == 8 and r['gap'] == g and r['delta'] == d)
                   for d in DELTAS] for g in GAPS])
    ax.imshow(M, cmap='RdYlGn', vmin=0, vmax=1)
    ax.set_xticks(range(len(DELTAS)), [str(d) for d in DELTAS]); ax.set_yticks(range(len(GAPS)), [str(g) for g in GAPS])
    for i in range(len(GAPS)):
        for j in range(len(DELTAS)):
            ax.text(j, i, 'path' if M[i, j] else 'no path', ha='center', va='center', fontsize=9)
    ax.set_xlabel('grid resolution Δ'); ax.set_ylabel('gap width w  (C-free gap = w − 0.6)')
    ax.set_title('Part 1: success (8-neighbor)')
    plt.tight_layout(); fig.savefig(os.path.join(RESULTS, 'part1_success.png'), dpi=120); plt.close(fig)

    # (2) Δ 에 따른 확장 노드 수, 시간  (gap = 1.4, 모두 성공하는 경우)
    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    for conn, mk in ((4, 's-'), (8, 'o-')):
        sel = [r for r in rows if r['conn'] == conn and r['gap'] == GAPS[0]]
        axs[0].loglog([r['delta'] for r in sel], [r['expanded'] for r in sel], mk, label='%d-neighbor' % conn)
        axs[1].loglog([r['delta'] for r in sel], [r['time'] for r in sel], mk, label='%d-neighbor' % conn)
    axs[0].set_ylabel('# expanded nodes'); axs[1].set_ylabel('time [s]')
    for a in axs:
        a.set_xlabel('Δ'); a.invert_xaxis(); a.grid(alpha=0.3, which='both'); a.legend()
    fig.suptitle('Part 1: cost of finer resolution (gap = %.1f)' % GAPS[0])
    plt.tight_layout(); fig.savefig(os.path.join(RESULTS, 'part1_scaling.png'), dpi=120); plt.close(fig)

    # (3) 경로 길이 / 실제 최단 거리
    fig, ax = plt.subplots(figsize=(6, 4))
    for conn, mk in ((4, 's-'), (8, 'o-')):
        sel = [r for r in rows if r['conn'] == conn and r['gap'] == GAPS[0]]
        ax.semilogx([r['delta'] for r in sel], [r['length_ratio'] for r in sel], mk, label='%d-neighbor' % conn)
    ax.axhline(1.0, color='k', lw=0.8); ax.invert_xaxis()
    ax.set_xlabel('Δ'); ax.set_ylabel('A* path length / true shortest'); ax.legend(); ax.grid(alpha=0.3)
    ax.set_title('Part 1: grid paths are longer (gap = %.1f)' % GAPS[0])
    plt.tight_layout(); fig.savefig(os.path.join(RESULTS, 'part1_length.png'), dpi=120); plt.close(fig)
    return rows


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--demo', action='store_true')
    ap.add_argument('--experiment', action='store_true')
    ap.add_argument('--gap', type=float, default=1.0)
    ap.add_argument('--delta', type=float, default=0.1)
    ap.add_argument('--conn', type=int, default=8, choices=[4, 8])
    ap.add_argument('--save', default=None, help='그림을 파일로 저장')
    a = ap.parse_args()
    if a.experiment:
        experiment()
    else:
        r = plan(a.gap, a.delta, a.conn)
        print('success:', r['path'] is not None, '| cost %.3f | length %.3f | true %.3f | expanded %d | peak %d | %.3fs'
              % (r['cost'], r['length'], r['true_length'], r['expanded'], r['peak_mem'], r['time']))
        draw(r, a.gap, a.delta, a.conn, a.save)
