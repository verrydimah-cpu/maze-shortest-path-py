# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/verrydimah-cpu/maze-shortest-path-py/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/verrydimah-cpu/maze-shortest-path-py/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

For every maze in the input file, print the number of moves in a shortest
4-directional path from `S` to `E`, or `-1` when `E` is unreachable.
Mazes are separated by one empty line; one answer line per maze, in order.

## How it runs

`main.py` (Python 3.13, standard library only) reads the single file in
`$MAKEFUN_INPUT_DIR` (fallback `/input`) and writes the matching `.out`
file to `$MAKEFUN_OUTPUT_DIR` (fallback `/output`):

```
python3 -P -s main.py
```

## Algorithm: a measured portfolio, not one search

No single search wins on every maze shape, so each large maze first gets
a short **bidirectional BFS probe** (a few thousand cells at most). The
probe resolves mazes where `S` or `E` sits in a tiny region outright —
the common no-path case — and otherwise its frontier sizes and levels
predict the answer length and each candidate method's cost. The cheapest
predicted method then finishes the maze:

- **Bitset BFS** — the whole grid is one Python `int`, one bit per cell,
  with the newline column kept as a wall bit so horizontal shifts can
  never wrap a row. One BFS level is a few big-int shifts/ORs/ANDs in C,
  so cost is *levels × grid size*. Superb on open, random-wall, lattice
  and room grids (answer near the Manhattan distance) and on no-path
  grids split by a wall; hopeless on long corridors, where the level
  count is the path length.
- **Plain level-by-level BFS** over a padded `bytearray` — newline bytes
  and padding rows act as walls, so neighbour checks need no bounds
  tests. Cost is *visited cells*. Best on perfect mazes and serpentines.
  When its frontier shrinks to one cell with one open neighbour it
  switches to a **corridor walk**: while the cell ahead is open and both
  side cells are closed it simply steps forward counting moves, with no
  frontier list or level machinery per cell, stopping at the first
  junction or side opening and handing that cell back to level BFS so
  no branch is ever skipped. The two frontier buffers are reused across
  levels rather than allocating a fresh list per level, and reaching
  `E` is detected once per level instead of by an index comparison on
  every neighbour.
- **Balanced bidirectional BFS** — expands the side with the smaller
  level (levels never differ by more than one, which makes meeting the
  other side's mark a proof of the exact answer). Best when loops make
  the two search diamonds much smaller than the whole grid.

Pure corridors are recognised by a tiny, non-growing probe frontier and
sent straight to plain BFS; the probe itself stops early once its two
levels together pass the Manhattan distance with a tiny combined
frontier, since that already proves a corridor and spending the rest
of the probe budget there would only delay the plain BFS. Input parsing
also tolerates CRLF line endings and extra blank lines around a maze,
even though the brief promises plain LF and exactly one empty line. If a bitset search ever runs far past its
predicted level count (a misjudged maze), it converts its visited set
back to a byte grid and hands its frontier to plain BFS instead of
starting over, so the worst case stays bounded. Small mazes skip the
probe and go straight to the bitset search. Output is deterministic.

## Measured numbers

Local machine, Python 3.12 (the grader runs 3.13), best of several runs:

- Public practice example (6 mixed mazes, ~277 KB): **47 ms** in-process
  vs **168 ms** for a reference-style deque BFS on the same input
  (answers `-1, 37, -1, 5170, 521, 1341`); 91 ms end-to-end wall
  including interpreter start.
- Synthetic worst-case tests of ~320,000 cells, end-to-end wall time
  including interpreter start (cap is 1.9 s): perfect maze 109 ms,
  serpentine corridor 139–145 ms, open grid 99 ms, 35% random walls
  107 ms, looped maze 97 ms, no-path wall split 84 ms, mixed test
  100 ms.
- On a 38-shape synthetic suite (open / random 12–37% / dense / perfect /
  looped / serpentine / lattice / rooms / split / diagonal / staircase /
  elongated, up to 320k cells), the portfolio totals **1.60 s** vs
  **2.40 s** for plain BFS alone and **2.41 s** for bidirectional BFS
  alone — within ~2% of an oracle that picks the best method per maze
  with hindsight (1.56 s).
- Correctness: 1,043 fuzz mazes (tiny, 1-row/1-column, bordered and
  borderless, random walls 0–65%, perfect, looped, serpentine, lattice,
  elongated) checked against a simple reference BFS, plus 745 forced
  bitset-to-BFS handover runs — zero mismatches. All three public
  examples reproduce their expected outputs byte for byte.
- Revision re-profile (in-process, best of 7, ~320k cells per shape):
  the serpentine was the weakest shape at 88 ms — a frontier of one
  cell for ~160,000 BFS levels, so per-level list allocation and
  neighbour bookkeeping dominated. The corridor walk above cuts it to
  **46 ms**; plain BFS alone on a 300k-cell perfect maze improves
  25.8 → 24.1 ms, and open (57 ms), 35% random walls (62 ms), looped
  (56 ms) and wall-split no-path (39 ms) shapes are unchanged within
  noise. A fresh 362-maze fuzz (random 0–65% walls, 1-row/1-column up
  to 1,900 long, perfect, looped, serpentine, split), each maze also
  run through plain BFS directly, shows zero mismatches against a
  reference BFS.
- Second revision pass: the early probe stop above (plus reusing the
  bidirectional search's frontier buffers across levels) takes the
  serpentine further, 46 → **44 ms**, with the other shapes unchanged
  within noise (perfect 26.5 ms, open 57 ms, 35% random 61 ms, looped
  56 ms, wall-split 39 ms, many-small + 37% random 62 ms, all
  in-process best-of-7 at ~320k cells). The 362-maze fuzz was re-run
  with zero mismatches, all three public examples still match their
  expected outputs byte for byte, and a CRLF input with extra blank
  lines between mazes now parses to the same answers.
