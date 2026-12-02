#!/bin/bash
# N_CU=4 vs ideal CSE and PLE/CSE bottleneck study (docs/NCU4_BOTTLENECK_STUDY.md): builds tb_core variants, runs all configs
#   scripts/ncu4_bottleneck.sh [out_dir]   (run from hw/ple-cse; default out_dir = <build>/e_ncu4)
# Prints "<config> rc=<n>" per config, then the tables of ncu4_bottleneck.py
set -u
cd "$(dirname "$0")/.."
B=$(realpath ../../build/accel)
OUT=${1:-$B/e_ncu4}
mkdir -p "$OUT"
make -j6 NCU=4 $B/tb_core_h/Vtb_core $B/tb_core_flat/Vtb_core $B/tb_core_rtlcse4_dual/Vtb_core $B/tb_core_rtlcse4_dual_flat/Vtb_core \
     $B/tb_core_rtlcse4/Vtb_core $B/tb_core_rtlcse4_flat/Vtb_core > "$OUT/build4.log" 2>&1 || { echo "build NCU=4 failed"; exit 1; }
make -j2 NCU=2 $B/tb_core_rtlcse2/Vtb_core $B/tb_core_rtlcse2_flat/Vtb_core > "$OUT/build2.log" 2>&1 || { echo "build NCU=2 failed"; exit 1; }
COM="+perf=1 +directed=0 +extra=0"
FL="+probs=6 +seeds=1"
cfgs=(
  "ideal_h|tb_core_h|+cse_mode=1 +lat=1 +ii=1"
  "ideal_f|tb_core_flat|$FL +cse_mode=1 +lat=1 +ii=1"
  "dual4_h|tb_core_rtlcse4_dual|"
  "dual4_f|tb_core_rtlcse4_dual_flat|$FL"
  "priv4_h|tb_core_rtlcse4|"
  "priv4_f|tb_core_rtlcse4_flat|$FL"
  "priv2_h|tb_core_rtlcse2|"
  "priv2_f|tb_core_rtlcse2_flat|$FL"
)
for ii in 2 3 4 6 8 12 16; do
  cfgs+=("ii${ii}_h|tb_core_h|+cse_mode=1 +lat=1 +ii=$ii" "ii${ii}_f|tb_core_flat|$FL +cse_mode=1 +lat=1 +ii=$ii")
done
for nu in 1 2 4 8 16; do
  cfgs+=("nu${nu}_h|tb_core_h|+cse_mode=2 +nu=$nu +lanes=8 +lat=4" "nu${nu}_f|tb_core_flat|$FL +cse_mode=2 +nu=$nu +lanes=8 +lat=4")
done
run1() {
  IFS='|' read -r name dir args <<< "$1"
  timeout -k 30 5400 $B/$dir/Vtb_core $COM $args > $OUT/$name.log 2>&1
  echo "$name rc=$?"
}
export -f run1; export B OUT COM
printf '%s\n' "${cfgs[@]}" | xargs -P 10 -I{} bash -c 'run1 "$@"' _ {}
python3 scripts/ncu4_bottleneck.py "$OUT"
