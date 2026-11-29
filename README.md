# Rubik's Cube solver

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/ardimakefun/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/ardimakefun/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A Rubik's Cube solver for the [make.fun bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129): one program (`main.ts`, Node 22) solves a set of 10 scrambled 3×3×3 cubes in a single run, as short as it can in the half-turn metric.

Two-phase search structure follows Kociemba's published algorithm as implemented in cubejs (MIT, Copyright (c) 2013-2017 Petri Lehtinen; (c) 2018 Ludovic Fernandez).

## How it works

My own implementation of Kociemba's two-phase algorithm, written from scratch in a single file:

- **Phase 1** drives the cube into the subgroup `<U, D, R2, F2, L2, B2>` (corners and edges oriented, middle-slice edges in the slice), guided by pruning tables over the flip, twist and slice coordinates.
- **Phase 2** finishes the cube inside that subgroup, guided by pruning tables over the corner/edge permutation coordinates and corner parity.
- All tables (move tables + pruning tables) are **computed at runtime** (~1.5 s, ~8 MB RAM) — the repository ships no lookup tables, so it stays far under the 1 MiB cap.
- Per cube: take the first solution (≤ 22 moves), then keep searching for a strictly shorter one until a fixed **node budget** (20 M nodes/cube) is spent. The best solution found is always written — no cube is ever left unanswered.
- **Deterministic**: the search is cut off by node count, never by the clock. The program reads no clock; two runs produce byte-identical output.

## Practice-set result (official scorer)

| cube | moves | points |
|------|------:|-------:|
| i001 | 16 | 812.500 |
| i002 | 21 | 608.163 |
| i003 | 20 | 592.000 |
| i004 | 21 | 555.556 |
| i005 | 19 | 767.313 |
| i006 | 20 | 592.000 |
| i007 | 20 | 592.000 |
| i008 | 19 | 698.615 |
| i009 | 20 | 712.000 |
| i010 | 20 | 650.000 |

**Total: 658,015 / 1,000,000** (average 19.6 moves; passed 10/10), vs the house two-phase baseline's 564,967 (average 21.8 moves). Runtime ~11 s on the dev VM for the whole set of 10, well inside the 60 s wall.

## Run locally

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## License

MIT — see [LICENSE](LICENSE).
