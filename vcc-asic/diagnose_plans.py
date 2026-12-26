"""Build the fixed-point reference for Panda stress fixtures."""
import ctypes as ct
import subprocess
from run import ROOT
from run_rtl import BASE


def compile_model(work):
    ref = BASE / 'ext/PLE-CSE/sw_rrtc'
    golden = BASE / 'hw/golden_v0'
    flags = ['gcc','-O2','-std=gnu11','-ffp-contract=off','-fPIC','-I',ref/'fx',
             '-I',ref/'src','-I',ref/'gen','-I',golden]
    subprocess.run([*flags, '-include','vcc_ref.h','-Dpc_sample=vcc_pc_sample',
                    '-c',ROOT/'diagnose_plans.c','-o','diagnose.o'],cwd=work,check=True)
    subprocess.run([*flags,'-shared','diagnose.o',ref/'fx/fx_env.c',ref/'fx/fx_ref_stub.c',
                    ref/'src/env.c',ref/'gen/problems_panda.c',golden/'vcc_ref.c',
                    '-lm','-o','diagnose.so'],cwd=work,check=True)
    lib = ct.CDLL(str(work/'diagnose.so'))
    lib.inspect_pose.restype = ct.c_double
    return lib
