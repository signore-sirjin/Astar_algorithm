"""
vis_graph.py  (제공 코드 - 수정하지 마세요)
볼록 다각형 C-obstacle 들 사이의 '실제 최단 경로'를 visibility graph 로 계산
(Part 1 의 Q1-2 에서 grid 경로 길이와 비교하는 기준값)
"""
import heapq
import numpy as np


def _strictly_inside(P, poly, eps=1e-7):
    """P (N, 2) 가 볼록 다각형(CCW) 내부에 엄밀히 들어가는지 (경계 위는 False)"""
    e = np.roll(poly, -1, axis=0) - poly
    rel = P[:, None, :] - poly[None, :, :]
    cross = e[None, :, 0] * rel[:, :, 1] - e[None, :, 1] * rel[:, :, 0]
    return (cross > eps).all(axis=1)


def _visible(a, b, polys, box, n=200):
    t = np.linspace(0, 1, n)[:, None]
    P = a + t * (b - a)
    xmin, xmax, ymin, ymax = box
    if ((P[:, 0] < xmin - 1e-9) | (P[:, 0] > xmax + 1e-9) | (P[:, 1] < ymin - 1e-9) | (P[:, 1] > ymax + 1e-9)).any():
        return False
    return not any(_strictly_inside(P, p).any() for p in polys)


def shortest_path_length(start, goal, cobs_polys, box):
    """
    start, goal : (x, y),  cobs_polys : 볼록 C-obstacle 다각형 리스트,  box : 기준점이 움직일 수 있는 범위
    반환: (최단 거리, 경로 점 리스트) / 경로가 없으면 (inf, None)
    """
    xmin, xmax, ymin, ymax = box
    nodes = [np.asarray(start, float), np.asarray(goal, float)]
    for p in cobs_polys:
        for v in p:
            if xmin <= v[0] <= xmax and ymin <= v[1] <= ymax and \
                    not any(_strictly_inside(v[None], q)[0] for q in cobs_polys):
                nodes.append(v.astype(float))
    n = len(nodes)
    dist = [np.inf] * n
    prev = [None] * n
    dist[0] = 0.0
    pq = [(0.0, 0)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        if u == 1:
            break
        for v in range(n):
            if v == u:
                continue
            w = np.linalg.norm(nodes[v] - nodes[u])
            if d + w < dist[v] and _visible(nodes[u], nodes[v], cobs_polys, box):
                dist[v] = d + w
                prev[v] = u
                heapq.heappush(pq, (dist[v], v))
    if not np.isfinite(dist[1]):
        return np.inf, None
    path, k = [], 1
    while k is not None:
        path.append(nodes[k])
        k = prev[k]
    return dist[1], path[::-1]
