# Lab 2: Two-way hypergraph partitioning (Fiduccia-Mattheyses)

An FM bisection of a netlist hypergraph with each side holding 45 to 55% of the cells. On the two larger public inputs it produces verifier-legal partitions with cut sizes of 90 and 39 nets; the hMETIS reference reaches 33 and 18.

![FM flow](../docs/img/fm_flow.svg)

## Problem

Input: a hypergraph in hMETIS format (number of nets and cells, then one net per line). Output: a side (0 or 1) for every cell. Goal: minimize the number of nets with cells on both sides.

## Approach

- `Cell` and `Net` objects with adjacency lists (`partition.hpp`). Each net keeps the number of its cells on each side, so the critical-net checks in a gain update are O(1) per net.
- One gain bucket list per side: sentinel heads for every gain in `[-pmax, +pmax]` (`pmax` = largest number of nets on one cell), doubly linked cell nodes, and a max-gain pointer.
- Cells have unit size, so a move is legal exactly when the source side is above the lower bound. When one side sits at the bound, the next cell is taken from the other side's bucket.
- Pass 1 starts with every cell on side 0 and is only there to build a balanced start: its best balanced prefix is kept even though its gain is negative. Passes 2 and later are standard FM passes (`fm.cpp`).

## Results

Measured with `g++ -O3` on an Intel Xeon at 2.1 GHz. Legality and cut come from the course `verifier`; hMETIS numbers from the course `shmetis` binary run as `shmetis <input> 2 5`.

| Input | Cells | Nets | FM cut | Side sizes | hMETIS cut | FM solve time |
|---|---|---|---|---|---|---|
| `input.hgr` | 5 | 3 | 1 | 3 / 2 | 1 | under 0.1 ms |
| `input2.txt.hgr` | 6,291 | 6,511 | 90 | 3,064 / 3,227 | 33 | 21 to 23 ms |
| `input3.txt.hgr` | 85,013 | 89,187 | 39 | 45,206 / 39,807 | 18 | 0.13 to 0.19 s |

Solve time is the program's own `clock()` measurement around `Solve()` over eight runs; it excludes file parsing.

![Cut size after each FM pass](../docs/img/fm_passes_cut.png)

The per-pass numbers come from `make trace` (same solver, logs each pass to stderr) and are in `docs/data/fm_passes.csv`. hMETIS does better because it coarsens the hypergraph and refines over several levels, while this is flat FM from a single start.

## Changes after submission (Dec 2026)

The graded version stopped after pass 1 (cut 335 and 43): the all-on-side-0 start made every balanced prefix of that pass negative, and the loop exits on a non-positive pass gain. It now keeps running FM passes until one gives no gain, and the gain buckets no longer keep a stale max-gain pointer that could end a pass early. Earlier in the cleanup I also added three missing standard headers (needed by g++ 13) and the optional `FM_TRACE` log.

## What I wrote vs what was provided

- Mine: `main.cpp`, `fm.h`, `fm.cpp`, `partition.hpp` and the `Makefile`.
- From the course: the assignment PDF and intro slides, the `verifier` and `shmetis` (hMETIS) binaries in `others/`, and the three input files.

`./run_all.sh` at the repository root builds this lab and checks all three inputs with the verifier.
