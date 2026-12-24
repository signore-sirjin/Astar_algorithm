# Assignment: A* Planning in C-space — 시작 코드

과제 설명 슬라이드("Assignment: A* Planning in C-space")와 함께 보세요. 이 폴더의 `# TODO` 부분을 구현하고, 실험 결과와 보고서 질문의 답을 정리해 제출합니다.

## 1. 환경

- Python 3, `numpy`, `matplotlib`만 사용합니다. 외부 planning / 그래프 라이브러리(OMPL, networkx 최단 경로 등)는 사용할 수 없습니다.
- Ubuntu 24.04 / ROS 2 Jazzy:
  ```bash
  sudo apt install python3-numpy python3-matplotlib
  ```
  Ubuntu 24.04는 시스템 Python에 `pip install`을 막아 두었습니다(PEP 668). pip가 필요하면 가상환경을 만드세요.
- macOS:
  ```bash
  python3 -m venv .venv && source .venv/bin/activate
  pip install numpy matplotlib
  ```

## 2. 폴더 구성

| 파일 | 내용 | 수정 |
|---|---|---|
| `astar.py` | 모든 Part 공통 A* | **구현** |
| `part1_triangle.py` | Part 1: 삼각형 로봇, (x, y) C-space, 좁은 통로 실험 | **구현** |
| `part2_car.py` | Part 2: Simple car, (x, y, θ) C-space, 26-neighbor A*, 실행 불가능 구간 분석 | **구현** |
| `part3_arm.py` | Part 3: n-link 팔, 토러스 C-space, DoF 실험 | **구현** |
| `common/cspace_common.py` | 회전·이동, 볼록 껍질, Minkowski sum, SAT 충돌 검사 (수업 데모와 동일) | 제공 |
| `common/hw_maps.py` | 로봇·장애물·시작/목표 정의 | 제공 |
| `common/arm.py` | n-link 팔 정기구학, 충돌 검사 | 제공 |
| `common/vis_graph.py` | visibility graph 최단 경로 (Q1-2 비교 기준) | 제공 |
| `tests/test_astar.py` | A* 자가 점검 | 제공 |

`common/` 폴더의 파일은 수정하지 마세요. 채점은 제공된 `common/`으로 진행합니다.

## 3. 구현할 함수

| Part | 함수 | 내용 |
|---|---|---|
| 공통 | `astar.astar` | f = C + h 순서의 A*. 목표를 queue에서 꺼낼 때 종료. 확장 노드 수, 최대 메모리 기록 |
| 1-1 | `part1_triangle.build_cspace_grid` | Minkowski sum으로 C-obstacle 계산 + 보수적 occupancy grid |
| 1-2 | `make_neighbors`, `make_heuristic` | 4-/8-이웃, 유클리드 heuristic |
| 1-3 | `experiment` 의 측정 루프 | gap × Δ × 이웃 방식 조합 실행 (그래프 저장 코드는 제공) |
| 2-1 | `part2_car.build_cspace_grid_3d` | θ 단면별로 Part 1 함수를 재사용해 (x, y, θ) 격자 생성 |
| 2-2 | `make_neighbors_26`, `make_heuristic_3d` | θ 원형 연결, 거리 가중치 ρ |
| Q2-1 | `analyze_feasibility` | 경로의 각 step을 ok / lateral / in-place / too-sharp로 분류 |
| 3-1 | `part3_arm.build_cspace_grid`, `make_neighbors`, `make_heuristic` | 충돌 검사로 격자 생성, 토러스(±180° 연결) 이웃 |
| 3-2 | `dof_experiment` 의 측정 루프와 n = 6 추정 | n = 2, 3, 4 측정 → 지수 함수로 외삽 |

## 4. 실행과 점검

```bash
python3 tests/test_astar.py                      # A* 점검: ALL PASSED 가 나와야 함

python3 part1_triangle.py --demo                 # gap 1.0, Δ 0.1 한 번 실행 + 그림
python3 part1_triangle.py --gap 0.8 --delta 0.25 --conn 4
python3 part1_triangle.py --experiment           # 1-3 전체 -> results/part1_*.csv, png

python3 part2_car.py                             # 2-2, 2-3, Q2-1
python3 part2_car.py --rho 1.0 --tol 30 --save results/part2.png

python3 part3_arm.py --two-link                  # 3-1
python3 part3_arm.py --two-link --no-wrap        # Q3-1 비교
python3 part3_arm.py --dof                       # 3-2 -> results/part3_dof.csv, png
```

모든 스크립트는 `--save 파일명.png`로 그림을 파일로 저장할 수 있습니다. n = 4 실험은 수 초에서 수십 초가 걸릴 수 있습니다.

## 5. 단순화한 가정 (보고서에서 언급해도 좋습니다)

- Part 1, 2: 셀의 일부라도 C-obstacle이나 workspace 밖과 겹치면 막힌 셀로 봅니다(보수적).
- Part 2: heading bin 안에서 θ가 변하는 것은 무시하고 대표 각도 하나로 C-obstacle을 계산합니다.
- Part 3: 격자 점에서만 충돌을 검사합니다(격자 점 사이는 검사하지 않음). 링크끼리의 자기 충돌은 고려하지 않습니다.

## 6. 제출

- 코드(zip): 이 폴더 전체. `results/`는 포함하지 않아도 됩니다.
- 보고서(PDF): Part별 방법, 그림, 표, 슬라이드의 보고서 질문(Q1-1 ~ Q3-2)에 대한 답.
# Astar_algorithm
