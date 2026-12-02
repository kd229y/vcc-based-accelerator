#!/bin/bash
# Phase IV extension (docs/SCENE_RT_MEMORY_REPORT.md section 5): ideal CSE vs dual4 (the ple_cse_build_top CSE) on all
# valid MBM problems 0..699, hierarchical, seed 0, tb_core +perf=1. Needs the tb_core_h and tb_core_rtlcse4_dual builds
# (scripts/ncu4_bottleneck.sh makes them).
#   scripts/ncu4_wide.sh [out_dir]   (run from hw/ple-cse; default out_dir = <build>/e_ncu4_wide)
set -u
cd "$(dirname "$0")/.."
B=$(realpath ../../build/accel)
OUT=${1:-$B/e_ncu4_wide}
mkdir -p "$OUT"
COM="+perf=1 +directed=0 +extra=0 +seeds=1"
jobs=()
for (( a = 0; a < 700; a += 50 )); do
  jobs+=("ideal_h|tb_core_h|+cse_mode=1 +lat=1 +ii=1|$a|$((a + 49))" "dual4_h|tb_core_rtlcse4_dual||$a|$((a + 49))")
done
run1() {
  IFS='|' read -r name dir args a b <<< "$1"
  timeout -k 30 5400 $B/$dir/Vtb_core $COM $args +gfirst=$a +glast=$b > $OUT/${name}_g$a.log 2>&1
  echo "$name $a-$b rc=$?"
}
export -f run1; export B OUT COM
printf '%s\n' "${jobs[@]}" | xargs -P 14 -I{} bash -c 'run1 "$@"' _ {} | sort
for n in ideal_h dual4_h; do
  cat $(ls $OUT/${n}_g*.log | sort -t g -k2 -n) | grep -E '^(PERF|PERFLD) ' > $OUT/$n.perf
  echo "$n runs=$(grep -c '^PERF ' $OUT/$n.perf) tb_core_errors_nonzero=$(grep -h TB_CORE $OUT/${n}_g*.log | grep -vc 'errors=0$')"
done
