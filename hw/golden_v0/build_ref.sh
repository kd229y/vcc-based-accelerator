#!/bin/bash
# libvccref.a = PLE-CSE's golden C library (libfxref.a sources) with our radial cull in front of fx_env_build:
# fx_ref.c is compiled with -Dpc_sample=vcc_pc_sample, nothing in ext/PLE-CSE is modified.
#   hw/golden_v0/build_ref.sh <out_dir>      -> <out_dir>/libvccref.a
set -e
cd "$(dirname "$0")/../.."
P=$PWD/ext/PLE-CSE/sw_rrtc
O=$(realpath -m ${1:-build/sys_v0}); mkdir -p $O/vccref
CF="-O2 -std=gnu11 -ffp-contract=off -fPIC -I$P/fx -I$P/src -I$PWD/hw/golden_v0"
lib=$O/libvccref.a
srcs="$P/fx/fx_ref.c $P/fx/fx_env.c $P/fx/fx_ref_stub.c $P/src/env.c $P/gen/problems_panda.c hw/golden_v0/vcc_ref.c"
if [ -f $lib ] && [ -z "$(find $srcs $P/fx/*.c $P/fx/*.h hw/golden_v0/vcc_ref.h -newer $lib 2>/dev/null | head -1)" ]; then exit 0; fi
( cd $O/vccref && rm -f *.o
  gcc $CF -include vcc_ref.h -Dpc_sample=vcc_pc_sample -c $P/fx/fx_ref.c
  for f in $P/fx/fx_env.c $P/fx/fx_ref_stub.c $P/src/env.c $P/gen/problems_panda.c $OLDPWD/hw/golden_v0/vcc_ref.c; do gcc $CF -c $f; done )
rm -f $lib && ar rcs $lib $O/vccref/*.o
echo "built $lib"
