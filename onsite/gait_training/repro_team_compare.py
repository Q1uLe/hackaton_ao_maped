"""Run participant/t3/tools/onsite_compare.py unchanged on Python 3.10 (the container image).

The team's tool uses hashlib.file_digest (Python >= 3.11); this wrapper adds an equivalent shim and then calls
the tool's main() with the same command-line arguments, e.g.
  python3 repro_team_compare.py --candidate weights/onsite_robust_residual.npz --turn-residual weights/residual.npz \
      --seed-base 722000 --workers 3 --output /runs/team/repro_722000.json     (run from participant/t3)
"""

import hashlib
import os
import sys
from pathlib import Path

if not hasattr(hashlib, "file_digest"):
    def file_digest(stream, name):
        h = hashlib.new(name)
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            h.update(chunk)
        return h
    hashlib.file_digest = file_digest

T3 = Path(os.environ.get("T3_ROOT", Path(__file__).resolve().parents[2] / "participant" / "t3"))
sys.path.insert(0, str(T3))
from tools import onsite_compare  # noqa: E402

if __name__ == "__main__":
    onsite_compare.main()
