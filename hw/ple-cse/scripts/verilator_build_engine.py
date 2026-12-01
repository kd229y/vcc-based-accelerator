#!/usr/bin/env python3
"""Work around Verilator 5.032's NBA/function-index internal error in a test copy.

The indexed write is identical after inlining low6_of. Production synthesis
continues to use the original build_engine.v.
"""
from pathlib import Path
import sys

src = Path(sys.argv[1]).read_text()
assert src.count("  function [") == 4
assert src.count("[low6_of(p_rdata)]") == 2
src = src.replace("  function [", "  function automatic [")
src = src.replace(
    "[low6_of(p_rdata)]",
    "[{p_rdata[42], p_rdata[26], p_rdata[10], p_rdata[41], p_rdata[25], p_rdata[9]}]",
)
Path(sys.argv[2]).write_text(src)
