# Lab 3: Die-to-die global router (A* on a two-layer g-cell grid)

A sequential A* global router that connects bump pairs between two chips on a shared routing area, with a horizontal and a vertical layer, edge capacities, per-cell costs and a via cost. The course test cases are not in this repository; on a 16-net synthetic case it routes every net in about 2 ms with a total wirelength of 5,400 units, 36 vias and 15 units of edge overflow.

## Problem

Each net connects bump *i* of chip 1 to bump *i* of chip 2. The routing area is a grid of g-cells. Layer M1 carries vertical wires and M2 horizontal wires, so every bend is a via. Inputs:

- `.gmp`: routing area, g-cell size, chip outlines and bump positions.
- `.gcl`: capacity of the left edge and bottom edge of every g-cell.
- `.cst`: weights alpha, beta, gamma, delta, the via cost, and one cost map per layer.

Output (`.lg`): for every net, its wire segments per layer and the vias between them.

## Approach

![Router flow](../docs/img/gr_flow.svg)

Everything is in `src/function.cpp`. In the open-list cost, `h` is the Manhattan distance to the target and `w = max(alpha, beta, gamma, delta) / 2`. The via cost is `delta * via_cost` plus `gamma` times the mean cell cost of both layers, and the edge penalty is `(usage + 1 - capacity) * 0.5 * max_cell_cost`. The open list is a vector kept sorted on insert (O(n) per insert), and there is no rip-up and reroute.

## Results

The course test cases (`../publicCase`) and the `Evaluator` that the `Makefile` refers to were not committed, so there are no official scores here.

To show the router running, `docs/gr_make_case.py` writes a small synthetic case in the same file format: two chips, 16 bump pairs with scrambled pairing, a vertical band where edge capacity drops from 3 to 1 (with two gaps), and a block of higher cell cost. This is a test input made for this README, not a course benchmark.

| Synthetic case | Value |
|---|---|
| Grid | 40 x 30 g-cells, g-cell 10 x 10 units |
| Nets routed | 16 of 16 |
| Total wirelength | 5,400 units |
| Vias | 36 |
| Edge overflow | 15 |
| Runtime | 1.4 to 2.4 ms over several runs (router's own `clock()` report) |

Wirelength, vias and overflow are computed by `docs/make_figures.py` from the router's `.lg` output (`docs/data/gr_demo/demo.lg`). Overflow is the sum over g-cell edges of `max(0, usage - capacity)`, counting a horizontal step into cell (i, j+1) on its left edge and a vertical step into cell (i+1, j) on its bottom edge. The course evaluator may define it differently.

![Routed nets on the synthetic case](../docs/img/gr_demo_routes.png)

The overflowed edges sit where several nets cross the capacity-1 band on the same row and on the bump columns inside chip 1. With nets routed once in a fixed order, an early net does not move out of the way of a later one; rip-up and reroute or net ordering by bounding box would be the next step.

## What I wrote vs what was provided

- Mine: all the code in this folder (`main.cpp`, `inc/function.h`, `src/function.cpp`) and the `Makefile`. No course starter code is included.
- From the course, not in the repository: the handout, the public test cases and the evaluator.
- Changed during the portfolio cleanup: `make clean` now only removes build outputs (it used to delete test-case outputs outside this folder and failed when they were missing).

`./run_all.sh` at the repository root builds the router and runs it on the synthetic case. With the course cases placed in `../publicCase/testcaseN/`, `make test` runs them.
