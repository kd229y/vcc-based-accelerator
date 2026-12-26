"""Run seven generated cell-boundary frames with the FPGA memory stand-in."""
from pathlib import Path
import tempfile

from run import build
from test_keep_cells import check_slots


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="vcc-smoke-") as tmp:
        path = Path(tmp)
        log = path / "compile.log"
        try:
            binary = build(path, True, 32, log, overlay=True, fpga=True, capture=True, line_points=64)
            check_slots(binary, path)
        except Exception:
            for trace in [log, path / "slots.log"]:
                if trace.exists():
                    print(trace.read_text()[-3000:])
            raise
