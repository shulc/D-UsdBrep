#!/usr/bin/env python3
"""Build the pinned kernel and C bridge; no USD, Python SDK, Packman or UI."""
from pathlib import Path
import os
import subprocess
from bootstrap import bootstrap

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    source = bootstrap()
    build = ROOT / ".build" / "native"
    subprocess.run(["cmake", "-S", str(ROOT), "-B", str(build), "-DCMAKE_BUILD_TYPE=Release",
                    "-DBUILD_TESTING=OFF", f"-DUSDBREP_SOURCE={source}"], check=True)
    jobs = os.environ.get("USDBREP_JOBS", str(min(os.cpu_count() or 1, 8)))
    if not jobs.isdecimal() or int(jobs) < 1:
        raise SystemExit("USDBREP_JOBS must be a positive integer")
    subprocess.run(["cmake", "--build", str(build), "--target", "dusdbrep", "--parallel", jobs], check=True)
