"""
arm.py  (제공 코드 - 수정하지 마세요)
n-link 평면 로봇팔의 정기구학과 충돌 검사 (벡터화)
"""
import numpy as np
from cspace_common import segments_collide_polygon


def fk_points(Q, L):
    """
    Q : (N, n) 관절각 [rad],  L : (n,) 링크 길이
    반환: (N, n+1, 2) 각 관절 위치 (0번 = base = 원점, 마지막 = 손끝)
    """
    Q = np.atleast_2d(Q)
    cum = np.cumsum(Q, axis=1)                                  # 절대 각도
    steps = np.stack([L * np.cos(cum), L * np.sin(cum)], -1)    # (N, n, 2)
    pts = np.concatenate([np.zeros((len(Q), 1, 2)), np.cumsum(steps, axis=1)], axis=1)
    return pts


def arm_collision(Q, L, obstacles, chunk=200_000):
    """
    Q : (N, n) 관절각 [rad] -> (N,) bool, 링크(선분) 중 하나라도 장애물과 교차하면 True
    (링크끼리의 자기 충돌은 고려하지 않음)
    """
    Q = np.atleast_2d(Q)
    out = np.zeros(len(Q), bool)
    for s in range(0, len(Q), chunk):
        P = fk_points(Q[s:s + chunk], L)
        hit = np.zeros(len(P), bool)
        for i in range(P.shape[1] - 1):
            for o in obstacles:
                hit |= segments_collide_polygon(P[:, i], P[:, i + 1], o)
        out[s:s + chunk] = hit
    return out
