#!/usr/bin/env python3
"""Complete headless wrapper suite; validates both pinned D compilers by default."""
from pathlib import Path
import argparse
import json
import os
import subprocess
import tempfile
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[1]
HOME_PATH = Path.home()
DEFAULT_DMD = HOME_PATH / ".local/dlang/dmd-2.113.0/dmd2/linux/bin64/dmd"
DEFAULT_LDC = HOME_PATH / ".local/dlang/ldc2-1.43.0-linux-x86_64/bin/ldc2"


def run(args, **kwargs):
    print("+", " ".join(map(str, args)), flush=True)
    return subprocess.run(list(map(str, args)), cwd=ROOT, check=True, **kwargs)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dmd", default=os.environ.get("DMD", str(DEFAULT_DMD)))
    parser.add_argument("--ldc", default=os.environ.get("LDC", str(DEFAULT_LDC)))
    args = parser.parse_args()
    compilers = [(args.dmd, "2.113.0"), (args.ldc, "1.43.0")]
    versions = {}
    # Qualify tools before starting an expensive build.
    for compiler, version in compilers:
        report = run([compiler, "--version"], capture_output=True, text=True).stdout
        first_line = report.splitlines()[0]
        if f"v{version}" not in first_line and f"({version})" not in first_line:
            raise SystemExit(f"Expected compiler {version}, got {first_line}")
        versions[compiler] = first_line
    run(["python3", "tools/build.py"])
    run(["cmake", "-S", ".", "-B", ".build/native", "-DCMAKE_BUILD_TYPE=Release", "-DBUILD_TESTING=ON"])
    run(["cmake", "--build", ".build/native", "--target", "native_contracts", "c_header_contract", "--parallel", "8"])
    run(["ctest", "--test-dir", ".build/native", "--output-on-failure"])
    for compiler, _ in compilers:
        run(["dub", "run", "--config=contracts", f"--compiler={compiler}", "--force"])
        run(["dub", "run", "--config=example", f"--compiler={compiler}", "--force"])
        with tempfile.TemporaryDirectory(prefix="consumer-", dir=ROOT / ".build") as directory:
            consumer = Path(directory)
            (consumer / "source").mkdir()
            (consumer / "source/app.d").write_text((ROOT / "tests/consumer.d").read_text())
            (consumer / "dub.json").write_text(json.dumps({
                "name": "usdbrep-consumer-check", "targetType": "executable",
                "dependencies": {"d-usdbrep": {"path": str(ROOT)}}}))
            command = ["dub", "run", f"--compiler={compiler}", "--force"]
            print("+ separate DUB consumer:", compiler, flush=True)
            subprocess.run(command, cwd=consumer, check=True)
    result = {"completed_utc": datetime.now(timezone.utc).isoformat(), "compilers": versions,
              "upstream_commit": (ROOT / "UPSTREAM_COMMIT").read_text().strip(),
              "checks": ["C header ABI", "native contracts", "DMD contracts", "DMD example", "DMD DUB consumer",
                         "LDC contracts", "LDC example", "LDC DUB consumer"], "status": "passed"}
    (ROOT / ".build/verification.json").write_text(json.dumps(result, indent=2) + "\n")
    print("Complete headless suite: passed", flush=True)


if __name__ == "__main__":
    main()
