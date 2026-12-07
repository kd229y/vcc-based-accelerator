#!/bin/bash
# System sim: build_engine_v0 + PLE-CSE ple_cse_top (real CSE) vs golden fx_ref_solve.
# usage: hw/sim/run_sys_v0.sh [N_CU] [problems...]      (needs Verilator >= 5, gcc; vectors from `make vectors-v0`)
set -eo pipefail
cd "$(dirname "$0")/../.."
NCU=${1:-1}; shift || true
NB=${NB:-2}                     # hash banks = stage-A lanes (2 or 4); NB=4 also needs +quad for 4 points per beat
PROBS=${@:-0}
export PATH="$HOME/.conda-envs/verilator/bin:$PATH"
A=ext/PLE-CSE/accel
grep -q "3 \* AOFF_W" $A/rtl/common/ple_cse_pkg.sv || { echo "In-tree PLE-CSE is missing 33-bit PTS offsets"; exit 1; }
B=$PWD/build/sys_v0
mkdir -p $B
hw/golden_v0/build_ref.sh $B
PKG="$A/rtl/common/ple_cse_pkg.sv $A/rtl/ple/ple_pkg.sv $A/rtl/ple/ple_robot_pkg.sv $A/rtl/cse/cse_cu_pkg.sv"
PLE=$(ls $A/rtl/ple/*.sv | grep -v _pkg.sv)
CSE=$(ls $A/rtl/cse/*.sv | grep -v _pkg.sv)
OBJ=$B/ncu${NCU}$([ $NB = 2 ] || echo _nb$NB)
if [ ! -x $OBJ/Vtb_sys_v0 ] || [ -n "$(find hw/rtl hw/tb hw/golden_v0 $A/rtl -newer $OBJ/Vtb_sys_v0 -name '*.*v' -o -newer $OBJ/Vtb_sys_v0 -name '*.c' | head -1)" ]; then
  verilator --binary --timing --assert -Wno-fatal -Wno-lint -Wno-style -I$A/rtl/common -Mdir $OBJ -GN_CU=$NCU -GNB=$NB -GLN=$NB \
    --top-module tb_sys_v0 $PKG $PLE $CSE $A/rtl/ple_cse_top.sv \
    hw/rtl/ram_sdp.v hw/rtl/ram_sdp_split.v hw/rtl/filter_bank_v0.v hw/rtl/stage_a_v0.v hw/rtl/build_engine_v0.v hw/tb/tb_sys_v0.sv hw/tb/sys_dpi.c \
    -CFLAGS "-I$PWD/ext/PLE-CSE/sw_rrtc/src -I$PWD/ext/PLE-CSE/sw_rrtc/fx -I$PWD/hw/golden_v0" \
    -LDFLAGS $B/libvccref.a -LDFLAGS -lm -o Vtb_sys_v0 > $OBJ.build.log 2>&1 || { tail -30 $OBJ.build.log; exit 1; }
fi
ARGS=""; i=0; for p in $PROBS; do case $p in +*) ARGS="$ARGS $p";; *) ARGS="$ARGS +p$i=$p"; i=$((i+1));; esac; done
$OBJ/Vtb_sys_v0 +vec=hw/vectors_v0 $ARGS | grep -E "TB_SYS|ERROR|fatal"
