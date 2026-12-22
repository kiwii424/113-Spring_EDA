"""Regenerate the measured data and figures used in the README.

Run from the repository root after building the labs:

    (cd Lab1_BDD && make) && (cd Lab2_partition && make all trace) \
        && (cd Lab3_GR && make)
    python3 docs/make_figures.py

Outputs go to docs/data/ (CSV, logs, router output) and docs/img/ (PNG).
docs/data/hmetis.csv is not produced here: it holds the cut sizes that the
course-provided hMETIS binary (Lab2_partition/others/shmetis, run as
`shmetis <input> 2 5`) reported on this machine; it needs 32-bit libc.
"""
import csv
import os
import re
import subprocess
import sys
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "docs", "data")
IMG = os.path.join(ROOT, "docs", "img")
os.makedirs(DATA, exist_ok=True)
os.makedirs(IMG, exist_ok=True)

# Palette (dataviz reference palette, light mode).
BLUE = "#257de0"
ORANGE = "#f47230"
INK = "#191919"
INK2 = "#666666"
GRID = "#e6e6e6"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.edgecolor": INK2,
    "axes.labelcolor": INK,
    "xtick.color": INK2,
    "ytick.color": INK2,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "savefig.dpi": 200,
})


def run(cmd, cwd=None, **kw):
    return subprocess.run(cmd, cwd=cwd, check=True, capture_output=True, text=True, **kw)


# ---------------------------------------------------------------- Lab1 BDD
def bdd_per_order():
    lab = os.path.join(ROOT, "Lab1_BDD")
    rows = []
    with tempfile.TemporaryDirectory() as tmp:
        for k in range(1, 5):
            lines = [l.strip().rstrip(".") for l in
                     open(os.path.join(lab, f"case{k}", f"case{k}.txt")).read().splitlines()]
            lines = [l for l in lines if l]
            expr, orders = lines[0], lines[1:]
            for order in orders:
                inp, out = os.path.join(tmp, "in.txt"), os.path.join(tmp, "out.txt")
                with open(inp, "w") as f:
                    f.write(f"{expr}.\n{order}.\n")
                run([os.path.join(lab, "Lab1"), inp, out])
                rows.append((f"case{k}", order, int(open(out).read().split()[0])))
    with open(os.path.join(DATA, "bdd_per_order.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["case", "order", "nodes"])
        w.writerows(rows)
    return rows


def plot_bdd(rows):
    cases = sorted({r[0] for r in rows})
    fig, axes = plt.subplots(1, len(cases), figsize=(10, 3.0), sharey=False)
    for ax, case in zip(axes, cases):
        sub = [r for r in rows if r[0] == case]
        best = min(r[2] for r in sub)
        ys = list(range(len(sub)))[::-1]
        for y, (_, order, n) in zip(ys, sub):
            ax.barh(y, n, height=0.6, color=BLUE if n == best else "#b8b8b8")
            ax.text(n + max(r[2] for r in sub) * 0.03, y, str(n),
                    va="center", fontsize=9, color=INK)
        ax.set_yticks(ys)
        ax.set_yticklabels([r[1] for r in sub], fontfamily="DejaVu Sans Mono", fontsize=8)
        ax.set_xlim(0, max(r[2] for r in sub) * 1.25)
        ax.set_title(case, loc="left", fontsize=10, color=INK)
        ax.tick_params(axis="y", length=0)
        ax.xaxis.grid(True, color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
    axes[0].set_ylabel("variable order")
    fig.supxlabel("ROBDD size in nodes, both terminals included "
                  "(blue: smallest, the value Lab1 writes)", fontsize=10, color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(IMG, "bdd_orderings.png"))
    plt.close(fig)


# ---------------------------------------------------------------- Lab2 FM
def fm_traces():
    """Run Lab2_trace and read the cut size after each pass from its stderr."""
    lab = os.path.join(ROOT, "Lab2_partition")
    traces = {}
    for name in ("input2.txt.hgr", "input3.txt.hgr"):
        with tempfile.TemporaryDirectory() as tmp:
            p = run([os.path.join(lab, "Lab2_trace"), os.path.join(lab, "input", name),
                     os.path.join(tmp, "out.txt")])
        log = p.stderr
        with open(os.path.join(DATA, f"fm_trace_{name.split('.')[0]}.log"), "w") as f:
            f.write(log)
        passes = []
        for line in log.splitlines():
            t = line.split()
            if t and t[0] == "pass" and int(t[1]) > 0:   # pass 0 = start, not balanced
                d = dict(zip(t[0::2], map(int, t[1::2])))
                passes.append(d)
        header = open(os.path.join(lab, "input", name)).readline().split()
        traces[name] = dict(passes=passes, nets=int(header[0]), cells=int(header[1]))
    with open(os.path.join(DATA, "fm_passes.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["input", "pass", "cut", "part0", "part1", "best_prefix", "pass_gain"])
        for name, tr in traces.items():
            for d in tr["passes"]:
                w.writerow([name, d["pass"], d["cut"], d["part0"], d["part1"],
                            d["best_prefix"], d["max_gain"]])
    return traces


def plot_fm(traces):
    hm = {r["input"]: r for r in csv.DictReader(open(os.path.join(DATA, "hmetis.csv")))}
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.4))
    for ax, (name, tr) in zip(axes, traces.items()):
        xs = [d["pass"] for d in tr["passes"]]
        ys = [d["cut"] for d in tr["passes"]]
        top = max(ys) * 1.18
        h = int(hm[name]["hmetis_cut"])
        ax.axhline(h, color=INK2, linewidth=1.2, linestyle=(0, (4, 3)), zorder=1)
        ax.text(xs[-1], h + top * 0.02, f"hMETIS {h}", color=INK, fontsize=9,
                ha="right", va="bottom")
        ax.plot(xs, ys, color=BLUE, linewidth=2, marker="o", markersize=6,
                markeredgecolor="white", markeredgewidth=1.5, zorder=3)
        ax.annotate(f"pass 1 (submitted version): {ys[0]}", (xs[0], ys[0]),
                    xytext=(6, 8), textcoords="offset points", va="bottom", fontsize=9,
                    color=INK)
        ax.annotate(f"final: {ys[-1]}", (xs[-1], ys[-1]), xytext=(0, 9),
                    textcoords="offset points", ha="right", va="bottom", fontsize=9,
                    color=INK)
        ax.set_xticks(xs)
        ax.set_xlim(0.6, xs[-1] + 0.4)
        ax.set_ylim(0, top)
        ax.set_xlabel("FM pass")
        ax.set_ylabel("cut size after the pass (nets)")
        ax.set_title(f"{name.split('.')[0]}: {tr['cells']:,} cells, {tr['nets']:,} nets",
                     loc="left", fontsize=10, color=INK)
        ax.yaxis.grid(True, color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
    fig.tight_layout()
    fig.savefig(os.path.join(IMG, "fm_passes_cut.png"))
    plt.close(fig)


# ---------------------------------------------------------------- Lab3 GR
def gr_demo():
    lab = os.path.join(ROOT, "Lab3_GR")
    case = os.path.join(DATA, "gr_demo")
    run([sys.executable, os.path.join(ROOT, "docs", "gr_make_case.py"), case])
    files = [os.path.join(case, f"demo.{e}") for e in ("gmp", "gcl", "cst", "lg")]
    p = run([os.path.join(lab, "D2DGRter")] + files)
    with open(os.path.join(case, "router_stdout.txt"), "w") as f:
        f.write(p.stdout)

    # read grid size and capacities back from the case files
    gmp = open(files[0]).read().split()
    ra_w, ra_h = int(gmp[3]), int(gmp[4])
    gw, gh = int(gmp[6]), int(gmp[7])
    nx, ny = ra_w // gw, ra_h // gh
    caps = open(files[1]).read().split()[1:]
    le = [[int(caps[2 * (i * nx + j)]) for j in range(nx)] for i in range(ny)]
    be = [[int(caps[2 * (i * nx + j) + 1]) for j in range(nx)] for i in range(ny)]
    cst = open(files[2]).read().split(".l")[1].split()
    cost1 = [[float(cst[i * nx + j]) for j in range(nx)] for i in range(ny)]

    nets, cur = [], None
    for line in open(files[3]):
        t = line.split()
        if not t:
            continue
        if t[0].startswith("n") and len(t) == 1:
            cur = dict(segs=[], vias=0)
        elif t[0] in ("M1", "M2"):
            cur["segs"].append((t[0], *map(int, t[1:5])))
        elif t[0] == "via":
            cur["vias"] += 1
        elif t[0] == ".end":
            nets.append(cur)

    # Edge usage: a horizontal step between g-cells (i,j) and (i,j+1) uses the
    # left edge of (i,j+1); a vertical step between (i,j) and (i+1,j) uses the
    # bottom edge of (i+1,j). Overflow = sum over edges of max(0, use - cap).
    use_le = [[0] * nx for _ in range(ny)]
    use_be = [[0] * nx for _ in range(ny)]
    wl = 0
    for net in nets:
        for layer, x1, y1, x2, y2 in net["segs"]:
            wl += abs(x2 - x1) + abs(y2 - y1)
            i1, j1 = y1 // gh, x1 // gw
            i2, j2 = y2 // gh, x2 // gw
            if i1 == i2:
                for j in range(min(j1, j2), max(j1, j2)):
                    use_le[i1][j + 1] += 1
            else:
                for i in range(min(i1, i2), max(i1, i2)):
                    use_be[i + 1][j1] += 1
    overflow = sum(max(0, use_le[i][j] - le[i][j]) + max(0, use_be[i][j] - be[i][j])
                   for i in range(ny) for j in range(nx))
    vias = sum(n["vias"] for n in nets)
    stats = dict(nets=len(nets), gcells=f"{nx}x{ny}", wirelength=wl, vias=vias,
                 overflow=overflow,
                 runtime=re.search(r"Time taken: (\S+)", p.stdout).group(1))
    with open(os.path.join(DATA, "gr_demo_metrics.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(stats.keys())
        w.writerow(stats.values())

    # ---- figure
    fig, ax = plt.subplots(figsize=(8, 6.2))
    for i in range(ny):
        for j in range(nx):
            if le[i][j] < 3:
                ax.add_patch(Rectangle((j * gw, i * gh), gw, gh, facecolor="#dcdcdc",
                                       edgecolor="none", zorder=0))
            elif cost1[i][j] > 3:
                ax.add_patch(Rectangle((j * gw, i * gh), gw, gh, facecolor="#fde3d5",
                                       edgecolor="none", zorder=0))
    for k in range(0, ra_w + 1, gw):
        ax.axvline(k, color="#f2f2f2", linewidth=0.5, zorder=0)
    for k in range(0, ra_h + 1, gh):
        ax.axhline(k, color="#f2f2f2", linewidth=0.5, zorder=0)
    # chips
    chips = [gmp[gmp.index(".c") + 1: gmp.index(".c") + 5]]
    second = [k for k, v in enumerate(gmp) if v == ".c"][1]
    chips.append(gmp[second + 1: second + 5])
    for c in chips:
        x, y, w, h = map(int, c)
        ax.add_patch(Rectangle((x, y), w, h, fill=False, edgecolor=INK2, linewidth=1.2,
                               zorder=1))
    # wires: draw at g-cell centres
    cx, cy = gw / 2, gh / 2
    for net in nets:
        for layer, x1, y1, x2, y2 in net["segs"]:
            ax.plot([x1 + cx, x2 + cx], [y1 + cy, y2 + cy],
                    color=BLUE if layer == "M1" else ORANGE, linewidth=1.6,
                    solid_capstyle="round", alpha=0.85, zorder=2)
    # edges used beyond capacity
    ox, oy = [], []
    for i in range(ny):
        for j in range(nx):
            if use_le[i][j] > le[i][j]:
                ox.append(j * gw)
                oy.append(i * gh + cy)
            if use_be[i][j] > be[i][j]:
                ox.append(j * gw + cx)
                oy.append(i * gh)
    ax.plot(ox, oy, "x", color="#dc3c3d", markersize=6, markeredgewidth=1.6, zorder=3)
    ax.set_xlim(0, ra_w)
    ax.set_ylim(0, ra_h)
    ax.set_aspect("equal")
    ax.set_xlabel("x (layout units, g-cell = 10)")
    ax.set_ylabel("y (layout units)")
    # legend
    from matplotlib.lines import Line2D
    handles = [Line2D([], [], color=BLUE, linewidth=2, label="M1 (vertical)"),
               Line2D([], [], color=ORANGE, linewidth=2, label="M2 (horizontal)"),
               Rectangle((0, 0), 1, 1, facecolor="#dcdcdc", label="edge capacity 1 (else 3)"),
               Rectangle((0, 0), 1, 1, facecolor="#fde3d5", label="cell cost +4"),
               Rectangle((0, 0), 1, 1, fill=False, edgecolor=INK2, label="chip outline"),
               Line2D([], [], marker="x", linestyle="", color="#dc3c3d", markersize=6,
                      markeredgewidth=1.6, label="edge over capacity")]
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.12),
              ncol=3, frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(IMG, "gr_demo_routes.png"))
    plt.close(fig)
    return stats


if __name__ == "__main__":
    rows = bdd_per_order()
    plot_bdd(rows)
    traces = fm_traces()
    plot_fm(traces)
    for k, v in traces.items():
        print(k, [(d["pass"], d["cut"]) for d in v["passes"]])
    print("GR demo:", gr_demo())
