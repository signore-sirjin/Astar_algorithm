"""
astar.py  [구현 과제]
모든 Part 에서 공통으로 사용하는 A* (Lec11 p.9–15)

그래프를 직접 만들지 않고, 콜백 함수로 정의합니다.
    neighbors(u)  -> [(v, cost), ...]   : u 에서 갈 수 있는 이웃과 간선 비용 (충돌 셀은 이미 제외되어 있어야 함)
    heuristic(u)  -> float              : u 에서 목표까지의 비용 추정치 (admissible 이어야 함)
노드는 hashable(예: 튜플)이면 무엇이든 됩니다.
"""
import heapq
import itertools
import math
import time


def astar(start, goal, neighbors, heuristic):
    """
    반환: dict
        path      : start ... goal 노드 리스트 (경로가 없으면 None)
        cost      : 경로 비용 (없으면 math.inf)
        expanded  : 확장한(queue 에서 꺼내 이웃을 펼친) 노드 수
        peak_mem  : 실행 중 (frontier queue 크기 + closed set 크기)의 최댓값
        time      : 실행 시간 [s]

    규칙 (과제 슬라이드 'A* specification')
      - frontier queue 는 f(q) = C(q) + h(q) 가 작은 순서 (heapq 사용)
      - 목표 노드를 queue 에서 꺼내는 순간 종료 (Lec11 p.15)
      - 같은 노드가 queue 에 여러 번 들어갈 수 있으므로, 꺼냈을 때 이미 closed 이면 건너뛴다
      - f 값이 같을 때 노드끼리 비교되지 않도록 (f, counter, node) 형태로 넣는다
    """
    t0 = time.perf_counter()
    # TODO: 구현하세요
    counter = itertools.count()
    heap = [] 
    g = {start: 0}
    heapq.heappush(heap, (g[start] + heuristic(start), next(counter), start))
    closed = set()
    path = []
    parent = dict()                               
    expanded, peak_mem = 0, 1
    found = False
    
    while heap:
        u = heapq.heappop(heap)[2]
        
        if u in closed:
            continue
        if (u == goal): 
            found = True
            break   

        closed.add(u)
        peak_mem = max(peak_mem, len(heap) + len(closed))


        expanded += 1
        
        for v, cost in neighbors(u):
            new_g = g[u] + cost
            if new_g < g.get(v, math.inf): 
                g[v] = new_g
                parent[v] = u
                heapq.heappush(heap, (g[v] + heuristic(v), next(counter), v))
                peak_mem = max(peak_mem, len(heap) + len(closed))
                if v in closed: closed.remove(v)

              
          
    t1 = time.perf_counter()
    if not found: return {
        "path": None,
        "cost": math.inf,
        "expanded": expanded,
        "peak_mem": peak_mem,
        "time": t1 - t0
        }
    
    current = goal
    while current != start:
        path.append(current)
        current = parent[current]
    path.append(start)
    path.reverse()


    t1 = time.perf_counter()
    return {"path": path, "cost": g[goal], "expanded": expanded, "peak_mem": peak_mem, "time": t1 - t0}
    #raise NotImplementedError('TODO')
