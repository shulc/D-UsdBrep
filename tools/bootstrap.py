#!/usr/bin/env python3
"""Fetch the exact upstream revision into an ignored dependency directory."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
URL = "https://github.com/NVIDIA-Omniverse/usd-brep.git"
PIN = (ROOT / "UPSTREAM_COMMIT").read_text().strip()


def run(*args, **kwargs):
    return subprocess.run(args, check=True, **kwargs)


def verify(path):
    head = run("git", "-C", str(path), "rev-parse", "HEAD", capture_output=True, text=True).stdout.strip()
    if head != PIN:
        raise SystemExit(f"Upstream revision mismatch: {head}; expected {PIN}")
    dirty = run("git", "-C", str(path), "status", "--porcelain", "--untracked-files=all",
                capture_output=True, text=True).stdout
    if dirty:
        raise SystemExit("Upstream checkout has modified or untracked files; refusing to build")


def bootstrap():
    destination = ROOT / "extern" / "usd-brep"
    if destination.exists():
        verify(destination)
        return destination
    destination.parent.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix=".usd-brep-", dir=destination.parent))
    try:
        env = dict(os.environ, GIT_LFS_SKIP_SMUDGE="1")
        run("git", "init", "-q", str(staging))
        run("git", "-C", str(staging), "fetch", "--depth", "1", URL, PIN, env=env)
        run("git", "-C", str(staging), "checkout", "--detach", "FETCH_HEAD", env=env)
        verify(staging)
        staging.rename(destination)
    finally:
        if staging.exists():
            shutil.rmtree(staging)
    return destination


if __name__ == "__main__":
    print(bootstrap())
