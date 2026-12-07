[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/xwJ09/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/xwJ09/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

# Rubik's Cube Solver — make.fun entry

An entry for the [rubiks-cube-solver-01-run-20261206 bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206) on make.fun.

## What it does

A single `main.ts` (Node 22, no dependencies, Node builtins only) solves 10
Rubik's cubes per run. Each cube is a 54-letter facelet string in Kociemba
order (U, R, F, D, L, B) read from `/input/<id>/cube.txt`, and the solution is
written to `/output/<id>/solution.txt` as space-separated moves
(U, U2, U', D, D2, D', R, R2, R', L, L2, L', F, F2, F', B, B2, B').

## Method

A Kociemba two-phase solver written from scratch in this session:

- **Cubie model** with the standard Kociemba move tables (corner/edge
  permutation and orientation), verified against the kit's cube definitions.
- **Coordinates**: twist (3^7), flip (2^11), slice (C(12,4)), corner
  permutation (8!), U/D-edge permutation (8!), middle-edge permutation (4!).
- **Pruning tables** built at startup by BFS: twist/flip, slice/flip,
  slice/twist (phase 1); corner/slice and edge/slice (phase 2).
- **Phase 1**: IDA* to a G1 state, enumerated across all two-move prefixes
  at depths d1..d1+6, so the search samples the phase-1 space broadly
  instead of clustering under a few first moves.
- **Phase 2**: IDA* inside G1 with an improvement-only bound. Candidates
  are ranked by a cheap lower bound (phase-1 length + phase-2 heuristic)
  so the expensive phase-2 solves go to the most promising states first.
- **Determinism**: all budgets are node counts, never the wall clock, so
  two runs produce byte-identical output. Every solution is verified by
  replaying it against the cube before it is written.

## Results (kit practice set)

| cube | par | moves | points |
|------|-----|-------|--------|
| i001 | 16 | 21 | 664.4 |
| i002 | 14 | 20 | 592.0 |
| i003 | 15 | 20 | 650.0 |
| i004 | 14 | 21 | 555.6 |
| i005 | 16 | 19 | 767.3 |
| i006 | 14 | 20 | 592.0 |
| i007 | 16 | 21 | 664.4 |
| i008 | 15 | 19 | 698.6 |
| i009 | 15 | 20 | 650.0 |
| i010 | 15 | 20 | 650.0 |

**Practice score: 648,428** (house baseline: 585,405), 10/10 solved,
verified with the kit's own scorer. Runtime ~15 s on this machine
(budget 60 s). Two runs are byte-identical.

## Usage

```sh
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=<output-dir> node main.ts
```

## License

MIT. See [LICENSE](LICENSE).
