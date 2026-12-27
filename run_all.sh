#!/usr/bin/env bash
# Build Lab1, Lab2 and Lab3 and run them on the inputs in this repository.
# Needs g++ and python3 (Linux, x86-64 for the Lab2 verifier).
set -euo pipefail
cd "$(dirname "$0")"
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT

echo "== Lab1: ROBDD size (Lab1 output vs reference answer)"
make -s -C Lab1_BDD >/dev/null
for k in 1 2 3 4; do
    ./Lab1_BDD/Lab1 "Lab1_BDD/case$k/case$k.txt" "$OUT/bdd$k.txt"
    printf "  case%s  %3s nodes  (reference %s)\n" "$k" \
        "$(tr -d '\r\n' < "$OUT/bdd$k.txt")" "$(tr -d '\r\n' < "Lab1_BDD/case$k/ans$k.txt")"
done

echo "== Lab2: FM bisection (checked with the course verifier)"
make -s -C Lab2_partition all >/dev/null
for f in input.hgr input2.txt.hgr input3.txt.hgr; do
    t=$(./Lab2_partition/Lab2 "Lab2_partition/input/$f" "$OUT/$f.out" | awk '/Time taken/ {print $7}')
    v=$(./Lab2_partition/others/verifier "Lab2_partition/input/$f" "$OUT/$f.out")
    cut=$(echo "$v" | awk -F': ' '/Minimum Cutting Edge/ {print $2}')
    ok=$(echo "$v" | grep -q "legal!" && echo legal || echo ILLEGAL)
    printf "  %-16s cut %4s  %s  FM time %s s\n" "$f" "$cut" "$ok" "$t"
done

echo "== Lab3: global router on the synthetic 16-net case (docs/gr_make_case.py)"
make -s -C Lab3_GR >/dev/null
python3 docs/gr_make_case.py "$OUT/gr" >/dev/null
./Lab3_GR/D2DGRter "$OUT/gr/demo.gmp" "$OUT/gr/demo.gcl" "$OUT/gr/demo.cst" "$OUT/gr/demo.lg" \
    | grep "Time taken" | sed 's/^/  /'
awk '/^n[0-9]+$/ {n++} /^M[12] / {wl += ($4>$2?$4-$2:$2-$4) + ($5>$3?$5-$3:$3-$5)} /^via$/ {v++}
     END {printf "  nets %d  wirelength %d  vias %d\n", n, wl, v}' "$OUT/gr/demo.lg"

echo "== KF-ATPG: not runnable here (framework removed, see KF-ATPG/README.md)"
