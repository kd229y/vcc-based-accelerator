#!/usr/bin/env bash
# All phase II batches of docs/SCENE_RT_MEMORY_REPORT.md (outputs in build/accel/meas_p2), then the analysis.
# Needs build/accel/tb_sys_v2/Vtb_sys_v2 and build/accel/tb_sys_v2_mem/Vtb_sys_v2 (make -C hw/ple-cse sys-v2-mem).
cd "$(dirname "$0")/../../.." || exit 1
S=hw/ple-cse/scripts/scene_meas.sh; O=build/accel/meas_p2; P=build/accel/tb_sys_v2/Vtb_sys_v2; M=build/accel/tb_sys_v2_mem/Vtb_sys_v2
$S $O A_mem_r97     $M +rate=97
$S $O D_seq_r200    $P +rate=200
$S $O B_build_r200  $P +rate=200 +noplan=1
$S $O H_build_r73   $P +rate=73  +noplan=1
$S $O C_build_r48   $P +rate=48  +noplan=1
CHUNK=50 $S $O F_ovl_r97 $P +rate=97 +overlap=1
for s in 1 2 3 4; do $S $O E_seed$s $P +rate=200 +seed=$s; done
for n in 10000 30000 50000; do for r in 200 97; do
  CHUNK=35 $S $O G_s${n}_r$r $P +rate=$r +noplan=1 +pstep=35 +samples=$n
done; done
TP="59 107 244 334 494 516 624 605 341 542"
mkdir -p $O/T
for p in $TP; do echo $p; done | xargs -P 5 -I{} sh -c \
  "timeout -k 5 900 $M +pfirst={} +plast={} +interlock=0 +capacity=0 +rate=97 +trace=$O/T/t > $O/T/p{}.log 2>&1"
grep -h '^SYS prob' $O/T/p*.log > $O/T/sys.log
echo "trace runs with errors=0: $(grep -h '^TB_SYS' $O/T/p*.log | grep -c 'errors=0$') of 10"
mkdir -p $O/out
python3 hw/ple-cse/scripts/scene_meas.py $O $O/out > $O/out/scene_meas.md
python3 hw/ple-cse/scripts/trace_ddr.py $O/T/sys.log $O/T/t $TP > $O/out/trace_ddr.md
python3 hw/ple-cse/scripts/scene_fig.py $O/out/m1_scenes.csv docs/figures/scene_time_cdf.svg
