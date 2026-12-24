"""
part3_arm.py  [구현 과제]  Part 3. n-link 로봇팔: 토러스 C-space 와 자유도 증가

실행 예
  python3 part3_arm.py --two-link                 # 3-1: 2-link C-space + A* + 그림
  python3 part3_arm.py --two-link --K 72 --no-wrap   # wrap-around 이웃 없이 (Q3-1 비교용)
  python3 part3_arm.py --dof                      # 3-2: n = 2, 3, 4 실험 (results/ 에 csv, png 저장)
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
from arm import fk_points, arm_collision  # noqa: E402
from hw_maps import P3_OBSTACLES, p3_link_lengths, p3_start, p3_goal, P3_2LINK_START, P3_2LINK_GOAL  # noqa: E402
from astar import astar  # noqa: E402

RESULTS = os.path.join(HERE, 'results')


def joint_values(K):
    """관절각 격자: a_k = -180° + k·(360°/K),  k = 0 … K-1   [rad]"""
    return -math.pi + np.arange(K) * 2 * math.pi / K


def deg_to_index(deg, K):
    return int(round((deg + 180.0) / (360.0 / K))) % K


# ---------------------------------------------------------------------------
# 3-1 / 3-2  C-space grid (충돌 검사로 계산)
# ---------------------------------------------------------------------------
def build_cspace_grid(n, K, L, obstacles):
    """
    n 개 관절, 관절당 K 칸의 격자 전체에 대해 충돌 여부를 계산한다.
    반환: occ, shape (K,)*n 의 bool 배열.  occ[k1, ..., kn] = 관절각 (a_k1, ..., a_kn) 에서 충돌이면 True
    힌트: np.meshgrid(..., indexing='ij') 로 모든 조합을 만들고 arm_collision() 에 한 번에 넘기세요 (벡터화).
          K**n 이 크면 메모리가 커집니다. 그 크기도 기록해 두세요 (Q3-2).
    """
    a = joint_values(K)
    # TODO: 구현하세요

    grids = np.meshgrid(*([a]*n), indexing='ij')
    Q = np.stack(grids, axis=-1)
    Q = Q.reshape(-1, n)
    collision = arm_collision(Q, L, obstacles)

    occ = collision.reshape((K,) * n)

    return occ


    #raise NotImplementedError('TODO')


# ---------------------------------------------------------------------------
# A* 이웃 / heuristic (토러스)
# ---------------------------------------------------------------------------
def make_neighbors(occ, K, wrap=True):
    """
    2n 개의 축 방향 이동: 한 관절만 ±1 칸 (비용 = 2π/K rad)
      - wrap=True  : 인덱스가 원형 (K-1 다음은 0)  ->  ±180° 가 이어진 토러스
      - wrap=False : 0 / K-1 경계를 넘을 수 없음   (Q3-1 비교용)
      - occupied 셀로는 이동 불가
    """
    n = occ.ndim
    step = 2 * math.pi / K
    # TODO: 구현하세요

    def neighbors(u):
        ls = [] 
        for i in range(n):
            for d in (-1, 1):
                v = list(u)
                v[i] += d

                if wrap:
                    v[i] = v[i] % K
                else:
                    if not (0 <= v[i] < K):
                        continue

                v = tuple(v)

                if occ[v]:
                    continue

                ls.append((v, step))

        return ls
    return neighbors
    #raise NotImplementedError('TODO')


def make_heuristic(goal, K, wrap=True):
    """관절 공간의 유클리드 거리 (wrap=True 이면 각 관절은 짧은 쪽으로 감은 차이) -> admissible"""
    step = 2 * math.pi / K
    # TODO: 구현하세요

    def heuristic(u):
        total = 0
        
        for i in range(len(goal)):
            d = abs(u[i] - goal[i])

            if wrap:
                d = min(d, K-d)

            total += d*d

        return math.sqrt(total)*step
    return heuristic
    #raise NotImplementedError('TODO')


# ---------------------------------------------------------------------------
# 실행 (제공)
# ---------------------------------------------------------------------------
def solve(n, K, wrap=True, start_deg=None, goal_deg=None):
    L = p3_link_lengths(n)
    occ = build_cspace_grid(n, K, L, P3_OBSTACLES)
    start_deg = p3_start(n) if start_deg is None else start_deg
    goal_deg = p3_goal(n) if goal_deg is None else goal_deg
    s = tuple(deg_to_index(v, K) for v in start_deg)
    g = tuple(deg_to_index(v, K) for v in goal_deg)
    assert not occ[s] and not occ[g], 'start/goal in collision'
    res = astar(s, g, make_neighbors(occ, K, wrap), make_heuristic(g, K, wrap))
    res.update(occ=occ, L=L, grid_nodes=K ** n, grid_bytes=occ.nbytes)
    return res


def draw_two_link(res, K, wrap, fname=None):
    import matplotlib
    if fname:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    fig, (aw, ac) = plt.subplots(1, 2, figsize=(13, 6.3))
    for o in P3_OBSTACLES:
        aw.add_patch(Polygon(o, fc='0.6', ec='k'))
    deg = np.rad2deg(joint_values(K))
    ac.imshow(res['occ'].T, origin='lower', cmap='Greys', alpha=0.75,
              extent=[-180, 180 , -180, 180])
    if res['path'] is not None:
        P = np.array([[deg[k] for k in c] for c in res['path']]) + 180.0 / K   # 셀 중심에 표시
        ac.plot(P[:, 0], P[:, 1], '.', color='tab:blue', ms=4)
        Q = np.deg2rad(np.array([[deg[k] for k in c] for c in res['path']]))
        pts = fk_points(Q, res['L'])
        for i in range(0, len(Q), max(1, len(Q) // 15)):
            aw.plot(pts[i, :, 0], pts[i, :, 1], '-o', ms=3, lw=2, alpha=0.35 + 0.65 * i / len(Q), color='tab:blue')
        aw.plot(pts[-1, :, 0], pts[-1, :, 1], '-o', ms=3, lw=3, color='tab:red')
    aw.set_xlim(-4, 4); aw.set_ylim(-4, 4); aw.set_aspect('equal'); aw.grid(alpha=0.2)
    aw.set_title('Workspace: arm motion (blue → red)')
    ac.set_xlabel('θ1 [deg]'); ac.set_ylabel('θ2 [deg]')
    ac.set_title('C-space (K=%d, wrap=%s): %s' % (K, wrap, 'cost %.2f rad, expanded %d' % (res['cost'], res['expanded'])
                                                  if res['path'] else 'NO PATH'))
    plt.tight_layout()
    if fname:
        fig.savefig(fname, dpi=120)
    else:
        plt.show()


def dof_experiment(ns=(2, 3, 4), K=36):
    """
    n 마다 solve(n, K) 를 실행해 다음을 기록하고 results/part3_dof.csv, results/part3_dof.png 로 저장
      n, grid_nodes(K^n), grid_bytes, cspace_time(격자 충돌 계산 시간), expanded, peak_mem, astar_time, cost
    그래프: n 에 따른 각 값 (y 축 log).  측정값으로 지수 함수를 맞춰 n = 6 의 시간/메모리를 추정해 출력
    """
    os.makedirs(RESULTS, exist_ok=True)
    import time
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows = []
    # n 마다 C-space 격자 계산 시간과 A* 결과를 측정해, 위 항목을 key 로 하는 dict 를 rows 에 추가하세요.
    # TODO: 구현하세요

    for n in ns:
        t0 = time.perf_counter()

        res = solve(n, K)

        total_time = time.perf_counter() - t0
        astar_time = res["time"]
        cspace_time = total_time - astar_time

        rows.append({
            "n": n,
            "grid_nodes": res["grid_nodes"],
            "grid_bytes": res["grid_bytes"],
            "cspace_time": cspace_time,
            "expanded": res["expanded"],
            "peak_mem": res["peak_mem"],
            "astar_time": astar_time,
            "cost": res["cost"]
        })
    
    #raise NotImplementedError('TODO')
    with open(os.path.join(RESULTS, 'part3_dof.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

    nn = np.array([r['n'] for r in rows], float)
    fig, ax = plt.subplots(figsize=(7.5, 5))
    for key, mk in (('grid_nodes', 'k-o'), ('expanded', 'b-s'), ('peak_mem', 'g-^')):
        ax.semilogy(nn, [r[key] for r in rows], mk, label=key)
    ax2 = ax.twinx()
    ax2.semilogy(nn, [r['cspace_time'] + r['astar_time'] for r in rows], 'r--d', label='total time [s]')
    ax.set_xlabel('n (DoF)'); ax.set_ylabel('count'); ax2.set_ylabel('time [s]', color='r')
    ax.set_xticks(nn); ax.grid(alpha=0.3, which='both')
    h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc='upper left')
    ax.set_title('Part 3: grid A* vs. DoF (K = %d)' % K)
    plt.tight_layout(); fig.savefig(os.path.join(RESULTS, 'part3_dof.png'), dpi=120); plt.close(fig)

    # 지수 함수 맞춤: log(y) = a + b·n  ->  n = 6 의 시간 / 확장 노드 수 / 메모리를 추정해 출력하세요 (Q3-2)
    # TODO: 구현하세요

    nn = np.array([r["n"] for r in rows], dtype=float)

    y = np.array([
        r["cspace_time"] + r["astar_time"]
        for r in rows
    ])

    targets = {
        "total_time": [r["cspace_time"] + r["astar_time"] for r in rows],
        "expanded": [r["expanded"] for r in rows],
        "peak_mem": [r["peak_mem"] for r in rows],
        "grid_bytes": [r["grid_bytes"] for r in rows]
    }
        
    for key, values in targets.items():
        y = np.array(values, dtype=float)

        if np.any(y <= 0):
            print(f"{key}: 양수가 아닌 값이 있어 예측할 수 없습니다.")
            continue

        b, a = np.polyfit(nn, np.log(y), 1)
        predicted = np.exp(a + b * 6)

        print(f"n=6 predicted {key}: {predicted:.3f}")

    #raise NotImplementedError('TODO')
    return rows


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--two-link', action='store_true')
    ap.add_argument('--dof', action='store_true')
    ap.add_argument('--K', type=int, default=72)
    ap.add_argument('--no-wrap', action='store_true')
    ap.add_argument('--save', default=None)
    a = ap.parse_args()
    if a.dof:
        dof_experiment()
    else:
        r = solve(2, a.K, wrap=not a.no_wrap, start_deg=P3_2LINK_START, goal_deg=P3_2LINK_GOAL)
        print('success:', r['path'] is not None, '| cost %.3f rad | expanded %d | peak %d | %.3fs'
              % (r['cost'], r['expanded'], r['peak_mem'], r['time']))
        draw_two_link(r, a.K, not a.no_wrap, a.save)
