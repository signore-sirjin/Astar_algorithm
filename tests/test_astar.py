"""
test_astar.py  (제공 코드) - A* 자가 점검용 테스트
실행:  python3 tests/test_astar.py
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from astar import astar  # noqa: E402


def grid_graph(grid, conn=4):
    """grid: 문자열 리스트, '#' = 막힘.  (r, c) 노드"""
    R, C = len(grid), len(grid[0])
    moves = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    if conn == 8:
        moves += [(1, 1), (1, -1), (-1, 1), (-1, -1)]

    def nb(u):
        r, c = u
        for dr, dc in moves:
            rr, cc = r + dr, c + dc
            if 0 <= rr < R and 0 <= cc < C and grid[rr][cc] != '#':
                yield (rr, cc), math.hypot(dr, dc)
    return nb


def h_zero(_):
    return 0.0


def euclid(goal):
    return lambda u: math.hypot(u[0] - goal[0], u[1] - goal[1])


def manhattan(goal):
    return lambda u: abs(u[0] - goal[0]) + abs(u[1] - goal[1])


OPEN = ['.....'] * 5
WALL = ['.....',
        '####.',
        '.....',
        '.####',
        '.....']
BLOCK = ['..#..',
         '..#..',
         '..#..',
         '..#..',
         '..#..']


def check(name, ok):
    print(('PASS  ' if ok else 'FAIL  ') + name)
    return ok


def main():
    s, g = (0, 0), (4, 4)
    ok = True
    r = astar(s, g, grid_graph(OPEN, 4), manhattan(g))
    ok &= check('open 5x5, 4-neighbor: cost 8', r['path'] is not None and abs(r['cost'] - 8) < 1e-9)
    r = astar(s, g, grid_graph(OPEN, 8), euclid(g))
    ok &= check('open 5x5, 8-neighbor: cost 4*sqrt(2)', abs(r['cost'] - 4 * math.sqrt(2)) < 1e-9)
    r = astar(s, g, grid_graph(WALL, 4), manhattan(g))
    ok &= check('zig-zag wall, 4-neighbor: cost 16', abs(r['cost'] - 16) < 1e-9)
    r = astar(s, g, grid_graph(BLOCK, 8), euclid(g))
    ok &= check('blocked: path is None, cost inf', r['path'] is None and math.isinf(r['cost']))
    r0 = astar(s, g, grid_graph(OPEN, 8), h_zero)
    r1 = astar(s, g, grid_graph(OPEN, 8), euclid(g))
    ok &= check('same cost with h=0 (Dijkstra) and Euclidean', abs(r0['cost'] - r1['cost']) < 1e-9)
    ok &= check('Euclidean expands fewer nodes than h=0', r1['expanded'] < r0['expanded'])
    r = astar(s, g, grid_graph(WALL, 4), manhattan(g))
    p = r['path']
    ok &= check('path starts at start, ends at goal, steps are adjacent',
                p[0] == s and p[-1] == g and all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 for a, b in zip(p, p[1:])))
    ok &= check('stats present', all(k in r for k in ('expanded', 'peak_mem', 'time')))
    print('\nALL PASSED' if ok else '\nSOME TESTS FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
