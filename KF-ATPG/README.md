# HW4: SAT-based path-delay-fault ATPG (robust and non-robust)

Path sensitization constraints for KF-ATPG, a circuit-SAT based path-delay-fault test generator from UCSB. With my two constraint builders, the tool found a two-vector test for all 10 target paths on both example circuits, under both the robust and the non-robust criterion, and its pattern files matched the answer files byte for byte.

The UCSB framework (KF-ATPG release 2.0, 2006, by Kai Yang, Li-C. Wang and Kwang-Ting Cheng; paper: "TranGen: A SAT-Based ATPG for Path-Oriented Transition Faults", ASP-DAC 2004, doi:10.1109/ASPDAC.2004.1337546) is marked for internal use only. It was removed from this repository for copyright reasons, so this folder cannot be built or run directly. The course distributed the framework to students; I found no public download.

![ATPG flow](../docs/img/atpg_flow.svg)

## Problem

A path-delay fault is a slow path from a primary input to a primary output. A test is a vector pair (v1, v2): v2 creates a rising or falling transition at the path input, and the off-inputs of every gate on the path must let that transition through. The framework expands the circuit into two time frames and hands the constraints to the CSAT solver, which returns a pattern pair or proves the path untestable. The assignment is to write the constraint builders for two sensitization criteria:

| On-input transition at a gate | Robust off-input (t0, t1) | Non-robust off-input (t0, t1) |
|---|---|---|
| controlling to non-controlling | X, ncv | X, ncv |
| non-controlling to controlling | ncv, ncv | X, ncv |

The extra time-frame-0 value in the robust case keeps a glitch on the side input from masking the transition.

## Results

The first c17 target path (rising at g6, through g166, g173 to g22) with the tests my builders produced. The difference is g2: the robust test holds it at 1 in both frames, the non-robust test only in frame 1.

![c17 path 1: robust vs non-robust test](../docs/img/atpg_c17_path1.svg)

Measured before the framework was removed, on the examples in `example/` (10 target paths each, under 10 ms per run).

| Circuit | Inputs | Gates | Criterion | Testable paths | Specified input bits | Same as answer file |
|---|---|---|---|---|---|---|
| c17 | 5 | 6 | Robust | 10 / 10 | 66 of 100 | yes (`case1_ans/c17_R.pttn`) |
| c17 | 5 | 6 | Non-robust | 10 / 10 | 50 of 100 | yes (`case1_ans/c17_NR.pttn`) |
| s27 | 7 | 12 | Robust | 10 / 10 | 89 of 140 | yes (`case2_ans/s27_R.pttn`) |
| s27 | 7 | 12 | Non-robust | 10 / 10 | 65 of 140 | yes (`case2_ans/s27_NR.pttn`) |

"Specified input bits" counts the 0/1 values (as opposed to X) over both vectors of all 10 tests. Robust tests fix more inputs because of the extra time-frame-0 constraints.

## What I wrote vs what was provided

- Mine: `AtpgObj::BuildFromPath_R` and `AtpgObj::BuildFromPath_NR`, now in [`path_constraints.cpp`](path_constraints.cpp). The `.pttn` files at the top of this folder are the outputs of my runs.
- From the course: the example circuits and path files (`example/`), the answer files (`case1_ans/`, `case2_ans/`), the assignment PDF and the slides.
- Removed (UCSB): all `kai_*` files, `GetLongOpt.*`, the bench parser, the prebuilt CSAT solver `csat_new1/libsat.a` with its headers, and the Makefile.
