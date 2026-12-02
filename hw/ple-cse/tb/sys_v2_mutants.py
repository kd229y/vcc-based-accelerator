#!/usr/bin/env python3
# Planted bugs for tb_sys_v2 (ple_cse_build_top): each must make the system test fail.
#   python3 tb/sys_v2_mutants.py <build_dir>      (run from hw/ple-cse; uses build/accel/libfxref.a)
# Prints one line per mutant and SYS_V2_MUTANTS killed=<k>/<n>; rc != 0 if any survives.
import os, re, shutil, subprocess, sys

B = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else "../../build/accel")
HW = os.path.abspath("..")
MUT = {
    # name: (file, old, new, what)
    "pts_axis": ("rtl/cse/cse_cu.sv", "py = $signed({3'b000, ret_gy,", "py = $signed({3'b000, ret_gx,",
                 "PTS offset decoded with the x cell origin on y"),
    "dir_occ": ("rtl/cse/cse_env_mem.sv", "return {w[15], (int'(w[SLOT_W-1:0]) >= N_CELL), w[CA_W-1:0]};",
                "return {1'b0, (int'(w[SLOT_W-1:0]) >= N_CELL), w[CA_W-1:0]};", "DIR occupied bit not stored"),
    "no_inhibit": ("rtl/ple_cse_build_top.sv", "assign start_inhibit = build_owns && req_buf == ple_env_buf;",
                   "assign start_inhibit = 1'b0;", "PLE start not blocked on the buffer being built"),
    "no_wait": ("rtl/ple_cse_build_top.sv",
                "assign be_go         = be_req && !be_busy && !be_start && !(plan_active && ple_env_buf == req_buf);",
                "assign be_go         = be_req && !be_busy && !be_start;", "build does not wait for the planner"),
}

def sh(cmd, log):
    with open(log, "w") as f:
        return subprocess.call(cmd, shell=True, stdout=f, stderr=subprocess.STDOUT)

RTL = subprocess.check_output(["make", "-s", "print-sys-v2-rtl"], text=True).split()
killed = 0
for name, (path, old, new, what) in MUT.items():
    d = os.path.join(B, "sys_v2_mut", name)
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(d)
    s = open(path).read()
    assert s.count(old) == 1, (name, s.count(old))
    mfile = os.path.join(d, os.path.basename(path))
    open(mfile, "w").write(s.replace(old, new))
    files = [mfile if os.path.abspath(f) == os.path.abspath(path) else f for f in RTL] + ["tb/tb_sys_v2.sv"]
    cmd = (f"verilator --binary --timing --assert -Wno-fatal -Wno-TIMESCALEMOD -Irtl/common -Mdir {d}/obj "
           f"--top-module tb_sys_v2 {' '.join(files)} -LDFLAGS {B}/libfxref.a -LDFLAGS -lm -o Vtb_sys_v2")
    if sh(cmd, os.path.join(d, "build.log")) != 0:
        print(f"{name:12s} BUILD_FAILED (see {d}/build.log)")
        continue
    log = os.path.join(d, "run.log")
    sh(f"timeout -k 10 1800 {d}/obj/Vtb_sys_v2 +pfirst=0 +plast=7 +pstep=7", log)
    out = open(log, errors="replace").read()
    m = re.search(r"TB_SYS .*errors=(\d+)", out)
    ok = m is not None and m.group(1) == "0" and "%Error" not in out
    verdict = "SURVIVED" if ok else "killed"
    killed += 0 if ok else 1
    first = next((l for l in out.splitlines() if "ERROR" in l or "%Error" in l or "fatal" in l), "")
    print(f"{name:12s} {verdict:8s} {what}  | {first[:100]}")
print(f"SYS_V2_MUTANTS killed={killed}/{len(MUT)}")
sys.exit(0 if killed == len(MUT) else 1)
