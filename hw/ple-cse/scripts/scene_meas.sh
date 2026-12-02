#!/usr/bin/env bash
# Phase II runs of docs/PLAN_SCENE_RT_MEMORY.md (M1 scene time, M2 memory access) on ple_cse_build_top.
#   scripts/scene_meas.sh <out_dir> <tag> <binary> [plusargs...]
# Splits problems 0..699 into contiguous chunks (JOBS, default nproc - 2) and runs them in parallel; each chunk
# writes <out_dir>/<tag>/c<k>.log, then all SYS / MEM lines go to <out_dir>/<tag>.log. Every run compares with
# the golden; the summary line counts the chunks whose TB_SYS line reports errors != 0.
#   PFIRST / PLAST / CHUNK override the problem range and chunk size.
set -u
out=$1; tag=$2; bin=$3; shift 3
jobs=${JOBS:-$(( $(nproc) - 2 ))}
pf=${PFIRST:-0}; pl=${PLAST:-699}
n=$(( pl - pf + 1 ))
chunk=${CHUNK:-$(( (n + jobs - 1) / jobs ))}
d=$out/$tag
mkdir -p "$d"
rm -f "$d"/c*.log
for (( a = pf; a <= pl; a += chunk )); do
  b=$(( a + chunk - 1 )); (( b > pl )) && b=$pl
  echo "$a $b"
done | xargs -P "$jobs" -L 1 bash -c \
  'timeout -k 10 7200 "$0" +pfirst=$1 +plast=$2 +interlock=0 +capacity=0 '"$*"' > "'"$d"'/c$1.log" 2>&1; echo "chunk $1-$2 rc=$?"' "$bin" \
  | sort -n -k2 > "$d/rc.txt"
cat $(ls "$d"/c*.log | sort -t c -k2 -n) | grep -E '^(SYS|SYS2|MEM|MEMSCENE) ' > "$out/$tag.log"
bad_rc=$(grep -vc 'rc=0$' "$d/rc.txt")
bad_err=$(grep -h '^TB_SYS' "$d"/c*.log | grep -vc 'errors=0$')
nchunk=$(ls "$d"/c*.log | wc -l)
ntb=$(grep -h '^TB_SYS' "$d"/c*.log | wc -l)
echo "SCENE_MEAS tag=$tag chunks=$nchunk tb_sys_lines=$ntb bad_rc=$bad_rc bad_errors=$bad_err scenes=$(grep -c '^SYS prob' "$out/$tag.log")"
