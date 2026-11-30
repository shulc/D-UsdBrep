# Validation

Qualified on Fedora Linux x86_64 with the pinned upstream revision in
`UPSTREAM_COMMIT`. Required compiler versions are DMD 2.113.0 and LDC 1.43.0.

Run the complete headless wrapper suite:

```sh
python3 tools/test.py
```

Or supply explicit toolchain paths:

```sh
python3 tools/test.py --dmd /path/to/dmd --ldc /path/to/ldc2
```

The suite runs native C/C++ ABI and ownership/geometry contracts, then the D
contracts, modeling example and a separate DUB consumer with each compiler. It verifies the requested
compiler versions before building. Successful runs write `.build/verification.json`;
that report and all executables/archives are intentionally excluded from Git.

Initial qualification on 2026-11-30 passed all eight checks in that report.
The example's dynamic dependencies were inspected with `ldd`: only the platform
C/C++/math runtime was required; no USD, Python, TBB or SMLib shared libraries.
Independent ownership, ABI and build review completed without remaining
blocking findings. These observations apply to the pinned Fedora build.

Additional qualification before publishing a release:

- Build a separate DUB consumer with this package as a local path dependency.
- Verify the linked executable has no USD/Python/TBB/SMLib shared dependencies.
- Check source packaging excludes `extern/`, `.build/`, `.dub/` and generated models.
- Preserve the wrapper license and upstream notices in binary distributions.

This is validation of the exposed headless kernel wrapper, not a claim that all
upstream modeling algorithms or its USD/viewer stack are qualified. No GUI or
full upstream asset suite is run by this project.
