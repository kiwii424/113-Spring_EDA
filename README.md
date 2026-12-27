# EDA algorithms in C++

Four course assignments in electronic design automation: BDD construction, FM partitioning, A* global routing and SAT-based path-delay ATPG. On the largest input, an 85,013-cell netlist, the FM partitioner finds a legal bisection with a cut of 39 nets in under 0.2 s.

| Folder | What I implemented | Result |
|---|---|---|
| [Lab1_BDD](Lab1_BDD/) | ROBDD construction with a unique table; minimum size over given variable orders | Matches the reference on all 4 public cases |
| [Lab2_partition](Lab2_partition/) | Fiduccia-Mattheyses bisection with gain buckets, 45 to 55% balance | Cut 90 and 39 on the two large inputs (hMETIS: 33 and 18) |
| [Lab3_GR](Lab3_GR/) | Sequential A* global router on a two-layer g-cell grid with via, cell and overflow costs | Synthetic 16-net case: all nets routed, 36 vias, overflow 15 (course cases not in repo) |
| [KF-ATPG](KF-ATPG/) | Robust and non-robust path sensitization constraints for a circuit-SAT ATPG | 10 of 10 paths testable on c17 and s27 in both modes; matched the answer files |

**Lab 2, FM partitioning:** cut size after each FM pass on the two large inputs. The dashed line is hMETIS on the same input.

![Lab 2: cut size after each FM pass](docs/img/fm_passes_cut.png)

**Lab 3, global routing:** my router's output on a small synthetic 16-net case. Blue is M1 (vertical), orange is M2 (horizontal), red crosses mark edges over capacity.

![Lab 3: routed nets on the synthetic case](docs/img/gr_demo_routes.png)

**KF-ATPG, path-delay ATPG:** one c17 target path with the robust and non-robust tests my constraint builders produced. Blue is the path, orange the off-inputs with their frame 0 → frame 1 values.

![KF-ATPG: c17 path 1, robust vs non-robust](docs/img/atpg_c17_path1.svg)

Run `./run_all.sh` (Linux, g++, python3) to build Labs 1 to 3 and print their results on the included inputs.

## What is mine

Labs 1, 2 and 3 are my own code. The course provided the handouts, inputs and checker binaries; Lab 3's test cases and evaluator are not in the repository. KF-ATPG keeps only the two constraint builders I wrote: the UCSB framework they plug into was removed for copyright reasons, so that folder does not build. Each folder's README lists the files.

## Course info

- Course: 電子設計自動化演算法與實作 (Electronic Design Automation Algorithms and Implementation)
- National Yang Ming Chiao Tung University, Department of Electrical and Computer Engineering, Spring 2025 (113-2)
- Instructors: 劉建男(Chien-Nan(Jimmy) Liu), 趙家佐(Chia-Tso(Mango) Chao)
- Course code 515152, permanent course number EEEC20106, 3 credits
