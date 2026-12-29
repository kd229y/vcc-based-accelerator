"""WSL. Compile the exact snapshots in {sram,delta}/rtl with the common host driver."""
from pathlib import Path
import sys, subprocess, tempfile, shutil
ROOT=Path(__file__).resolve().parent
PKG=["ple_cse_pkg.sv","ple_pkg.sv","ple_robot_pkg.sv","cse_cu_pkg.sv"]
BASE=["ram_sdp.v","ram_sdp_split.v","stage_a_v0.v","filter_bank_v0.v","build_engine_v0_selected.v"]
def build(kind):
    out=ROOT/"results"/kind
    out.mkdir(exist_ok=True,parents=True)
    with tempfile.TemporaryDirectory(prefix='single-build-') as temp:
        w=Path(temp)
        for d in [ROOT/kind/"rtl",(ROOT/kind if kind=="stream" else ROOT)/"host"]:shutil.copytree(d,w,dirs_exist_ok=True)
        delta=kind=="delta"
        src=PKG+sorted(p.name for pat in ("cse_*.sv","ple_*.sv") for p in w.glob(pat) if p.name not in PKG)+BASE
        if kind=="stream":src+=['mem_array_model_burst.sv','asic_pts_store.sv']
        else:src+=['cell_overlay.sv','mem_array_model_burst.sv','asic_pts_store.sv','build_engine_v0.v','vcc_dynamic_build.sv'] if delta else ['sram_pts_store.sv']
        defs=["-DYCB_NOR","-DVCC_ASIC","-DVCC_ENDPOINT_CHECK","-DVCC_CAPTURE_MAP"]+(['-DVCC_DELTA'] if delta else [])
        cmd=['verilator','--cc','--exe','--build','--timing','-j','2','-Wno-fatal','--timescale','1ns/1ps','-I.','--top-module','ycb_sim_top',f'-GDYNAMIC={int(delta)}',*defs,'-DYCB_NOR_DYNAMIC','-CFLAGS',' '.join(defs),*src,'ycb_sim_top.sv','single.cpp']
        with (out/'compile.log').open('w') as log:
            subprocess.run(cmd,cwd=w,stdout=log,stderr=subprocess.STDOUT,check=True)
        shutil.copyfile(w/'obj_dir/Vycb_sim_top',out/'sim')
        print(kind,'built',flush=True)
if __name__=='__main__':
    for k in sys.argv[1:] or ['sram','delta']:build(k)
