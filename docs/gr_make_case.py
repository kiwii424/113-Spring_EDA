"""Write a small synthetic die-to-die global-routing case for Lab3_GR.

The course test cases and evaluator are not in this repository, so this
script builds a small input in the same file format that the router's
parser reads (.gmp / .gcl / .cst). It is only meant to exercise the
router for the README figure; it is not a course benchmark.

Layout: two chips side by side, 16 bump pairs, a low-capacity band in
the middle of the routing area with two gaps, and a high-cost block.
"""
import os
import random
import sys

out_dir = sys.argv[1] if len(sys.argv) > 1 else "gr_demo"
os.makedirs(out_dir, exist_ok=True)
rng = random.Random(7)

GW, GH = 10, 10            # g-cell size
NX, NY = 40, 30            # g-cells per row / column
W, H = NX * GW, NY * GH

chip1 = (30, 50, 60, 200)   # x, y, w, h relative to routing-area origin
chip2 = (310, 50, 60, 200)
N_NETS = 16

# Bumps on a 2-column grid inside each chip, cell-aligned.
def bumps(chip):
    x0, y0, w, h = chip
    pts = []
    for k in range(N_NETS):
        col, row = k % 2, k // 2
        bx = 10 + col * 30           # relative to chip origin
        by = 10 + row * 20
        pts.append((bx, by))
    return pts

b1 = bumps(chip1)
b2 = bumps(chip2)
rng.shuffle(b2)                      # scramble the pairing so nets cross

with open(os.path.join(out_dir, "demo.gmp"), "w") as f:
    f.write(f".ra\n0 0 {W} {H}\n.g\n{GW} {GH}\n")
    f.write(".c\n%d %d %d %d\n.b\n" % chip1)
    for i, (x, y) in enumerate(b1, 1):
        f.write(f"{i} {x} {y}\n")
    f.write(".c\n%d %d %d %d\n.b\n" % chip2)
    for i, (x, y) in enumerate(b2, 1):
        f.write(f"{i} {x} {y}\n")

# Edge capacities: 3 everywhere, 1 inside a vertical band at x-cells 19..20,
# except two gaps (rows 5..8 and 21..24) that keep capacity 3.
def cap(i, j):
    if 19 <= j <= 20 and not (5 <= i <= 8 or 21 <= i <= 24):
        return 1
    return 3

with open(os.path.join(out_dir, "demo.gcl"), "w") as f:
    f.write(".ec\n")
    for i in range(NY):
        for j in range(NX):
            c = cap(i, j)
            f.write(f"{c} {c}\n")

# Cell costs: base 1.0 plus small noise, and a high-cost block.
def cost(i, j, layer):
    c = 1.0 + 0.2 * rng.random()
    if 12 <= i <= 17 and 10 <= j <= 29:
        c += 4.0
    return c

with open(os.path.join(out_dir, "demo.cst"), "w") as f:
    f.write(".alpha 1.0\n.beta 2.0\n.gamma 1.0\n.delta 1.0\n.v 2.0\n")
    for layer in (1, 2):
        f.write(".l\n")
        for i in range(NY):
            f.write(" ".join(f"{cost(i, j, layer):.2f}" for j in range(NX)) + "\n")

print(f"wrote {out_dir}/demo.gmp, demo.gcl, demo.cst ({NX}x{NY} g-cells, {N_NETS} nets)")
