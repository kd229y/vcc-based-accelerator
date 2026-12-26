"""Source layout shared by simulation and FPGA preparation."""
from pathlib import Path
ROOT = Path(__file__).resolve().parent
BASE = ROOT.parents[2]
PACKAGES = ["ple_cse_pkg.sv", "ple_pkg.sv", "ple_robot_pkg.sv", "cse_cu_pkg.sv"]
BUILDER = ["ram_sdp.v", "ram_sdp_split.v", "stage_a_v0.v", "filter_bank_v0.v", "build_engine_v0_selected.v"]
