"""Write the flow diagrams in docs/img/*_flow.svg.

Plain SVG with a white background, so the diagrams read the same in GitHub's
light and dark themes. Run: python3 docs/make_diagrams.py
"""
import os
from xml.sax.saxutils import escape

IMG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "img")

INK = "#191919"
INK2 = "#666666"
LINE = "#8a8a8a"
ACCENT = "#257de0"
ACCENT_FILL = "#eaf2fc"
FILL = "#f6f6f6"
FONT = ("-apple-system, BlinkMacSystemFont, 'Segoe UI', Helvetica, Arial, "
        "sans-serif")


class Svg:
    def __init__(self, w, h):
        self.w, self.h = w, h
        self.parts = []

    def box(self, x, y, w, h, lines, accent=False, bold_first=True, fill=None,
            size=13, dashed=False):
        stroke = ACCENT if accent else LINE
        bg = fill or (ACCENT_FILL if accent else FILL)
        dash = ' stroke-dasharray="5 4"' if dashed else ""
        self.parts.append(
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="{bg}" '
            f'stroke="{stroke}" stroke-width="1.4"{dash}/>')
        lh = size + 5
        y0 = y + h / 2 - (len(lines) - 1) * lh / 2
        for i, t in enumerate(lines):
            weight = "600" if (i == 0 and bold_first) else "400"
            color = INK if (i == 0 and bold_first) else INK2 if bold_first else INK
            self.text(x + w / 2, y0 + i * lh, t, size=size if i == 0 else size - 1,
                      weight=weight, color=color)

    def text(self, x, y, t, size=12, weight="400", color=INK, anchor="middle"):
        self.parts.append(
            f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" '
            f'fill="{color}" text-anchor="{anchor}" dominant-baseline="middle">'
            f'{escape(t)}</text>')

    def arrow(self, pts, label=None, label_at=None, color=LINE, anchor="middle"):
        d = "M " + " L ".join(f"{x} {y}" for x, y in pts)
        self.parts.append(
            f'<path d="{d}" fill="none" stroke="{color}" stroke-width="1.4" '
            f'marker-end="url(#ah)"/>')
        if label:
            lx, ly = label_at
            self.text(lx, ly, label, size=11, color=INK2, anchor=anchor)

    def save(self, name):
        head = (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" '
            f'viewBox="0 0 {self.w} {self.h}" font-family="{FONT}">\n'
            f'<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" '
            f'markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
            f'<path d="M 0 0 L 10 5 L 0 10 z" fill="{LINE}"/></marker></defs>\n'
            f'<rect width="100%" height="100%" fill="#ffffff"/>\n')
        with open(os.path.join(IMG, name), "w") as f:
            f.write(head + "\n".join(self.parts) + "\n</svg>\n")


def bdd():
    s = Svg(900, 330)
    s.box(20, 40, 150, 70, ["SOP function", "ab+cD  (D = not d)"])
    s.box(20, 170, 150, 70, ["Parse", "OR of ANDs of literals"])
    s.arrow([(95, 110), (95, 168)])
    # recursion panel
    s.box(230, 20, 400, 290, [""], accent=True, bold_first=False)
    s.text(430, 42, "build(i) for one variable order x1 ... xn", size=13, weight="600")
    s.box(250, 62, 360, 42, ["i = n: evaluate the SOP on the assignment, return 0 or 1"],
          bold_first=False, fill="#ffffff", size=12)
    s.box(250, 122, 360, 42, ["else: low = build(i+1, xi=0),  high = build(i+1, xi=1)"],
          bold_first=False, fill="#ffffff", size=12)
    s.box(250, 182, 360, 42, ["low == high: return low  (redundant test)"],
          bold_first=False, fill="#ffffff", size=12)
    s.box(250, 242, 360, 52, ["unique table, key (xi, low, high):",
                              "return the existing node, or create one"],
          bold_first=False, fill="#ffffff", size=12)
    for y in (104, 164, 224):
        s.arrow([(430, y), (430, y + 16)])
    s.arrow([(170, 205), (228, 205)], "each order", (199, 193))
    s.box(690, 70, 190, 70, ["Count nodes", "BFS from the root,", "plus reached terminals"])
    s.box(690, 200, 190, 60, ["Output", "minimum size over orders"])
    s.arrow([(630, 105), (688, 105)])
    s.arrow([(785, 140), (785, 198)])
    s.save("bdd_flow.svg")


def fm():
    s = Svg(900, 360)
    s.box(20, 30, 170, 64, ["Hypergraph", "cells, nets (hMETIS format)"])
    s.box(20, 140, 170, 110, ["Pass 1: start", "all cells on side 0,", "move to side 1,",
                              "keep best balanced", "prefix"])
    s.arrow([(105, 94), (105, 138)])
    # pass loop
    s.box(250, 20, 410, 320, [""], accent=True, bold_first=False)
    s.text(455, 42, "FM pass (passes 2, 3, ...)", size=13, weight="600")
    steps = [
        ["compute gains, fill one gain-bucket list per side"],
        ["take the max-gain unlocked cell whose move keeps",
         "each side at 45 to 55% of the cells"],
        ["move it, lock it, update gains on its critical nets"],
        ["record cumulative gain; best balanced prefix so far"],
    ]
    ys = [62, 118, 188, 244]
    hs = [40, 52, 40, 40]
    for y, h, t in zip(ys, hs, steps):
        s.box(270, y, 370, h, t, bold_first=False, fill="#ffffff", size=12)
    s.arrow([(455, 102), (455, 116)])
    s.arrow([(455, 170), (455, 186)])
    s.arrow([(455, 228), (455, 242)])
    # loop back while unlocked cells remain
    s.arrow([(640, 264), (652, 264), (652, 144), (642, 144)])
    s.text(660, 197, "until all", size=11, color=INK2, anchor="start")
    s.text(660, 211, "cells locked", size=11, color=INK2, anchor="start")
    s.box(270, 296, 370, 34, ["undo the moves after the best prefix"],
          bold_first=False, fill="#ffffff", size=12)
    s.arrow([(455, 284), (455, 294)])
    s.arrow([(190, 195), (248, 195)])
    s.box(740, 290, 150, 46, ["pass gain > 0 ?"])
    s.arrow([(640, 313), (738, 313)])
    s.arrow([(770, 290), (770, 30), (662, 30)])
    s.text(764, 14, "yes: next pass", size=11, color=INK2, anchor="end")
    s.box(790, 120, 100, 64, ["Output", "side of", "every cell"])
    s.arrow([(840, 290), (840, 186)])
    s.text(846, 250, "no", size=11, color=INK2, anchor="start")
    s.save("fm_flow.svg")


def gr():
    s = Svg(900, 330)
    s.box(20, 30, 170, 86, ["Inputs", ".gmp  area, chips, bumps", ".gcl  edge capacities",
                            ".cst  weights, cost maps"])
    s.box(20, 170, 170, 70, ["G-cell grid", "M1 vertical, M2 horizontal,", "edge usage = 0"])
    s.arrow([(105, 116), (105, 168)])
    s.box(250, 20, 410, 290, [""], accent=True, bold_first=False)
    s.text(455, 42, "for net i in input order: A* from bump i (chip 1)",
           size=13, weight="600")
    s.text(455, 60, "to bump i (chip 2)", size=13, weight="600")
    steps = [
        ["pop the open-list cell with the lowest cost",
         "γ·cost so far + α·wirelength + β·overflow + w·h"],
        ["expand 4 neighbours; step pays the next cell's cost",
         "on the layer of the move (M2 for x, M1 for y)"],
        ["+ via cost when the direction changes layer;",
         "+ penalty when the edge is already at capacity"],
        ["at the target: trace back, add the path's",
         "edge usage to the grid"],
    ]
    for k, t in enumerate(steps):
        y = 78 + k * 56
        s.box(270, y, 370, 46, t, bold_first=False, fill="#ffffff", size=12)
        if k:
            s.arrow([(455, y - 10), (455, y - 2)])
    s.arrow([(190, 205), (248, 205)])
    s.box(720, 244, 160, 70, ["Next net", "sees the congestion", "left by earlier nets"],
          dashed=True)
    s.arrow([(640, 279), (718, 279)])
    s.arrow([(800, 244), (800, 190), (662, 190)])
    s.box(720, 50, 160, 56, ["Output .lg", "segments and vias"])
    s.arrow([(640, 78), (718, 78)])
    s.text(679, 64, "after the", size=11, color=INK2)
    s.text(679, 92, "last net", size=11, color=INK2)
    s.save("gr_flow.svg")


def atpg():
    s = Svg(920, 300)
    s.box(20, 40, 160, 70, ["Target path", "gates on the path,", "rising or falling"])
    s.box(20, 190, 160, 60, ["Circuit", ".bench netlist"])
    s.box(240, 20, 230, 230, [""], accent=True, bold_first=False)
    s.text(355, 40, "My constraint builders", size=13, weight="600")
    s.box(255, 58, 200, 52, ["path input: (t0, t1) =", "(0, 1) rising, (1, 0) falling"],
          bold_first=False, fill="#ffffff", size=12)
    s.box(255, 122, 200, 52, ["each off-input: t1 = ncv", "(1 for AND/NAND, 0 for OR/NOR)"],
          bold_first=False, fill="#ffffff", size=12)
    s.box(255, 186, 200, 52, ["robust only: also t0 = ncv",
                              "when on-input goes ncv to cv"],
          bold_first=False, fill="#ffffff", size=12)
    s.arrow([(180, 75), (238, 75)])
    s.box(570, 50, 160, 60, ["CSAT solver", "circuit SAT"])
    s.arrow([(470, 80), (568, 80)])
    s.text(519, 66, "(net, value)", size=11, color=INK2)
    s.text(519, 94, "pairs", size=11, color=INK2)
    s.box(570, 180, 160, 70, ["Two time frames", "circuit copied as", "_t0 and _t1"])
    s.arrow([(100, 250), (100, 285), (650, 285), (650, 252)])
    s.arrow([(650, 180), (650, 112)])
    s.box(780, 20, 125, 60, ["SAT", "vector pair (v1, v2)"], size=12)
    s.box(780, 100, 125, 50, ["UNSAT", "path untestable"], size=12)
    s.arrow([(730, 70), (778, 52)])
    s.arrow([(730, 95), (778, 122)])
    s.save("atpg_flow.svg")


if __name__ == "__main__":
    bdd()
    fm()
    gr()
    atpg()
