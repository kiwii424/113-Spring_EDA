# Lab 1: ROBDD size under different variable orders

Builds a reduced ordered BDD for a sum-of-products function under each given variable order and reports the smallest node count. It reproduces the reference answer on all four public cases (6, 12, 11 and 42 nodes).

## Problem

Input: one Boolean function in SOP form (`ab+cD.`, uppercase means complemented) followed by several variable orders. Output: the minimum ROBDD size over those orders, counting internal nodes and both terminals.

## Approach

![BDD construction flow](../docs/img/bdd_flow.svg)

The construction enumerates all 2^n assignments, so its cost doubles with each added variable; the public cases have at most 10 variables. There is no ITE operator or computed table: reduction happens bottom-up during the expansion, through the `low == high` check and the unique table.

## Results

Measured on the four cases in this folder (g++ 13.3, Linux); each run took about 10 ms or less.

| Case | Variables | Orders given | Lab1 output | Reference (`ansN.txt`) |
|---|---|---|---|---|
| case1 | 4 | 2 | 6 | 6 |
| case2 | 10 | 2 | 12 | 12 |
| case3 | 9 | 3 | 11 | 11 |
| case4 | 8 | 4 | 42 | 42 |

The figure runs each order on its own (`docs/make_figures.py`) to show how much the order matters.

![ROBDD size per variable order](../docs/img/bdd_orderings.png)

## What I wrote vs what was provided

- Provided by the course: the assignment (`Lab1.pdf`) and the four public cases with reference answers (`caseN/caseN.txt`, `caseN/ansN.txt`).
- Written by me: `main.cpp` (parser, BDD construction, unique table, node count) and the `Makefile`.

`./run_all.sh` at the repository root builds this lab and runs the four cases.
