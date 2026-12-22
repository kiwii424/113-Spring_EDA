"""Draw the first c17 target path with the two-vector tests my constraint
builders produced (robust and non-robust), as one SVG.

Reads KF-ATPG/example/c17.bench, c17.path_not and the pattern files
KF-ATPG/c17_R.pttn, c17_NR.pttn, simulates both time frames with 3-valued
logic, and writes docs/img/atpg_c17_path1.svg.
"""
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KF = os.path.join(ROOT, "KF-ATPG")
OUT = os.path.join(ROOT, "docs", "img", "atpg_c17_path1.svg")


def short(n):
    # g6GAT_3_ -> g6, g_166_ -> g166
    m = re.match(r"g_?(\d+)", n)
    return "g" + m.group(1)


def read_bench(path):
    pis, gates = [], {}
    for line in open(path):
        line = line.strip()
        if line.startswith("INPUT("):
            pis.append(line[6:-1])
        elif "=" in line:
            out, rhs = [s.strip() for s in line.split("=")]
            typ, args = rhs.split("(")
            gates[out] = (typ.strip(), [a.strip() for a in args.rstrip(")").split(",")])
    return pis, gates


def read_paths(path):
    paths = []
    for line in open(path):
        if line.startswith("@"):
            tok = line.split()
            paths.append((tok[1], tok[2:]))
    return paths


def read_patterns(path):
    lines = [l.strip() for l in open(path) if re.fullmatch(r"[01X]+", l.strip())]
    return [(lines[i], lines[i + 1]) for i in range(0, len(lines), 2)]


def nand(a, b):
    if a == "0" or b == "0":
        return "1"
    if a == "1" and b == "1":
        return "0"
    return "X"


def simulate(pis, gates, vec):
    val = dict(zip(pis, vec))
    pending = dict(gates)
    while pending:
        for out, (typ, ins) in list(pending.items()):
            if all(i in val for i in ins):
                assert typ == "NAND"
                val[out] = nand(*ins_vals(val, ins))
                del pending[out]
    return val


def ins_vals(val, ins):
    return [val[i] for i in ins]


pis, gates = read_bench(os.path.join(KF, "example", "c17.bench"))
trans, path = read_paths(os.path.join(KF, "example", "c17.path_not"))[0]
tests = {
    "R": read_patterns(os.path.join(KF, "c17_R.pttn"))[0],
    "NR": read_patterns(os.path.join(KF, "c17_NR.pttn"))[0],
}

# fixed layout for c17 (short names)
POS = {
    "g1": (70, 70), "g3": (70, 135), "g6": (70, 200), "g2": (70, 265), "g7": (70, 330),
    "g169": (270, 100), "g166": (270, 200), "g173": (450, 240), "g171": (450, 320),
    "g22": (630, 150), "g23": (630, 290),
}
BLUE, ORANGE, GRAY, INK, MUTED = "#257de0", "#d9661f", "#b8bcc4", "#1f2328", "#59636e"
GW, GH = 64, 38
PANEL_H = 420


def panel(mode, y0):
    v1, v2 = tests[mode]
    f0 = simulate(pis, gates, v1)
    f1 = simulate(pis, gates, v2)
    on = set(path)
    on_edges = {(path[i], path[i + 1]) for i in range(len(path) - 1)}
    off_inputs = set()
    for i in range(1, len(path)):
        for src in gates[path[i]][1]:
            if src != path[i - 1]:
                off_inputs.add((src, path[i]))
    s = []
    top = []
    label = "Robust (R)" if mode == "R" else "Non-robust (NR)"
    s.append(f'<text x="20" y="{y0 + 28}" font-size="17" font-weight="600" fill="{INK}">{label}</text>')
    s.append(f'<text x="20" y="{y0 + 50}" font-size="13" fill="{MUTED}">test from {mode == "R" and "c17_R.pttn" or "c17_NR.pttn"}: '
             f'v1 = {v1}, v2 = {v2} (inputs g1 g2 g3 g6 g7)</text>')
    y0 += 40
    # wires
    for out, (_, ins) in gates.items():
        for k, src in enumerate(ins):
            sx, sy = POS[short(src)]
            tx, ty = POS[short(out)]
            sx += GW / 2 if short(src) in ("g169", "g166", "g173", "g171") else 18
            ty += (-9 if k == 0 else 9)
            tx -= GW / 2
            edge = (src, out)
            if edge in on_edges:
                col, w = BLUE, 3.5
            elif edge in off_inputs:
                col, w = ORANGE, 2.2
            else:
                col, w = GRAY, 1.4
            mx = (sx + tx) / 2
            (top if col != GRAY else s).append(f'<path d="M{sx},{sy + y0} H{mx} V{ty + y0} H{tx}" fill="none" stroke="{col}" stroke-width="{w}"/>')
            if edge in off_inputs:
                top.append(f'<text x="{mx + 6}" y="{ty + y0 - 6}" font-size="13" font-weight="600" fill="{ORANGE}">'
                         f'{f0[src]}→{f1[src]}</text>')
    s += top
    # outputs
    for o in ("g22GAT_10_", "g23GAT_9_"):
        x, y = POS[short(o)]
        col = BLUE if o == path[-1] else GRAY
        s.append(f'<path d="M{x + GW / 2},{y + y0} H{x + GW / 2 + 40}" stroke="{col}" stroke-width="{3.5 if o == path[-1] else 1.4}"/>')
    # gates
    for g in gates:
        x, y = POS[short(g)]
        col = BLUE if g in on else INK
        s.append(f'<rect x="{x - GW / 2}" y="{y + y0 - GH / 2}" width="{GW}" height="{GH}" rx="8" fill="#ffffff" '
                 f'stroke="{col}" stroke-width="{2.2 if g in on else 1.2}"/>')
        s.append(f'<text x="{x}" y="{y + y0 - 2}" font-size="12" text-anchor="middle" fill="{MUTED}">NAND</text>')
        s.append(f'<text x="{x}" y="{y + y0 + 13}" font-size="13" text-anchor="middle" fill="{col}" font-weight="600">{short(g)}</text>')
        if g in on:
            s.append(f'<text x="{x}" y="{y + y0 - GH / 2 - 6}" font-size="12" text-anchor="middle" fill="{BLUE}">'
                     f'{f0[g]}→{f1[g]}</text>')
    # primary inputs
    for p in pis:
        x, y = POS[short(p)]
        col = BLUE if p == path[0] else INK
        s.append(f'<circle cx="{x}" cy="{y + y0}" r="5" fill="{col}"/>')
        s.append(f'<text x="{x - 12}" y="{y + y0 + 5}" font-size="13" text-anchor="end" fill="{col}">{short(p)}</text>')
        s.append(f'<text x="{x + 14}" y="{y + y0 - 8}" font-size="12" fill="{MUTED}">{f0[p]}→{f1[p]}</text>')
    return s


body = panel("R", 0) + panel("NR", PANEL_H)
legend_y = 2 * PANEL_H + 10
body += [
    f'<line x1="20" y1="{legend_y}" x2="50" y2="{legend_y}" stroke="{BLUE}" stroke-width="3.5"/>',
    f'<text x="58" y="{legend_y + 5}" font-size="13" fill="{INK}">target path, rising at g6 (values: frame 0 → frame 1)</text>',
    f'<line x1="20" y1="{legend_y + 24}" x2="50" y2="{legend_y + 24}" stroke="{ORANGE}" stroke-width="2.2"/>',
    f'<text x="58" y="{legend_y + 29}" font-size="13" fill="{INK}">off-inputs and their values under each criterion</text>',
]
H = legend_y + 50
svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="760" height="{H}" viewBox="0 0 760 {H}" '
       f'font-family="-apple-system, Segoe UI, Helvetica, Arial, sans-serif">'
       f'<rect width="760" height="{H}" fill="#ffffff"/>' + "".join(body) + "</svg>\n")
open(OUT, "w").write(svg)
print("wrote", OUT)
