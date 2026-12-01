# D-UsdBrep

D bindings to the modeling kernel in [NVIDIA USD BRep](https://github.com/NVIDIA-Omniverse/usd-brep).
The package builds the pinned SMLib/SM_API C++ sources and a small C ABI bridge into
one static archive. There is no dependency on a renderer, UI, Python SDK, OpenUSD,
Packman, CUDA or an NVIDIA GPU.

This is a **kernel binding**. The upstream project's name is USD BRep; this first
API does not include OpenUSD scene import/export or a `BrepArray` schema plugin.
It supports native SMLib `.smb` persistence. It is not a STEP/IGES translator.

## Build

Tested target: Fedora Linux x86_64. Requires Git, Python 3, CMake >=3.20, a C++17
compiler, DUB, and a D compiler. No D package dependencies. macOS/Windows have not
been qualified; the build does not claim support for them.

```sh
python3 tools/bootstrap.py
dub build --compiler=/path/to/dmd
dub run --config=example --compiler=/path/to/dmd
```

DUB invokes `tools/build.py`, which checks the upstream pin and builds the C++
archive. The first invocation downloads the source from GitHub; later builds
reuse the clean checkout. `USDBREP_JOBS` controls build parallelism (default: at
most eight). Build artifacts are under `.build/` and excluded from version control.

The exact upstream revision is recorded in `UPSTREAM_COMMIT`:
`9701dd0cf4b8f4fe379290b3032e9407deb220df`. Both the bootstrap script and CMake
reject a different revision, tracked modifications or untracked source additions.
Upstream is fetched into ignored `extern/usd-brep/`; no upstream source is vendored
in the wrapper repository. No Git submodule is required.

A solid with a planar end face and straight walls can be edited with
`Body.planarFaceNormal(face)` and `Body.movedPlanarFace(face, distance)`.
The distance is signed in body coordinates. The selected cap and its blends
translate rigidly. On a box with four rounded upper edges, moving a side face
resizes the two longitudinal blends and keeps all four radii and their
mitred intersections. The operation retains vertex, edge and face labels and
refuses unsupported boundaries or a displacement that collapses the walls.

For a box with one circular edge round, four around a common face, or all twelve edges rounded,
`boxRoundRadius(face, inward)` returns the radius in body units and an inward
unit bisector for dragging. `resizedBoxRound(face, radius)` rebuilds the exact
body with independent radii after a native file round trip. Recognition uses
the six planes in body coordinates and the circular extrusions tangent to them.
Face labels survive. New edges or vertices at a split corner receive empty
labels when their source correspondence is ambiguous.

## Use

```d
import usdbrep;

auto block = Body.box(Vec3(0, 0, 0), Vec3(20, 20, 5));
auto drill = Body.cylinder(Vec3(10, 10, -1), 2, 7);
auto result = block.booleanWith(drill, BooleanOperation.subtract);

// Both inputs are still usable. Scope exit destroys each native handle once.
auto mesh = result.tessellate(TessellationOptions(0.02, 15, 15, 0, 0));
auto data = mesh.arrays();
// data.points, indices, faceSizes, sourceFaces and cornerNormals are D-owned.
```

For a local DUB dependency:

```json
"dependencies": { "d-usdbrep": { "path": "../D-UsdBrep" } }
```

Select an edge from the exact source body, then create a filleted result:

```d
uint[] selectedEdges = [0];
auto rounded = block.filleted(selectedEdges, 0.5);
auto edge = block.edgeInfo(0); // endpoints and arc length
```

Profiles are arrays of independently owned curves:

```d
Curve[1] profile;
profile[0] = Curve.circle(Vec3(0, 0, 0), 2);
auto tube = Body.extrude(profile, Vec3(0, 0, 1), 5);
```

Circle profiles lie in XY; cylinders and cones extend along +Z from the base
center. Box origin is its minimum corner. Rotation/revolution angles and
tessellation angle criteria use degrees. Lengths use consistent caller-defined
model units. Tessellation chord height is an absolute distance in those units.

## API scope

- Primitives: box, sphere, cylinder, cone, torus.
- Boolean: union, difference, intersection, with non-consuming input semantics.
- Transform: translate, rotate about an axis, nondegenerate scale; plane cut
  removes the positive half-space and leaves an open boundary (no cap).
- Fillets: selected edges, all edges, all-edge chamfer; linear/circular/blend
  profiles for selected-edge fillets. A linear profile is not synonymous with
  the native constant-distance chamfer solver.
- Shell and offset, including the native extended-offset option.
- Boundary topology snapshots: persistent caller labels, exact vertex positions, edge endpoint references, ordered face-loop uses, seam/closed flags, and bounded trimmed-edge sampling. Labels are preserved by SMB; local array ordinals are not persistent IDs.
- Queries: topology counts, vertex positions, edge endpoints/length, manifold
  classification, volume, surface area, bounds and closest point.
- Curves: line segment, XY circle, interpolating cubic spline, parameter domain
  and point evaluation. Linear and rotational sweeps from curve profiles.
- Strict complete tessellation, double-precision coordinates, per-corner normals
  and source-face indices. No partial meshes are silently accepted.
- Native SMLib `.smb` read/write, ASCII or binary.

This is a useful subset, not a declaration of every upstream `SmApi*` overload.
Surface control-net editing, vertex bevel, topology mutation, polygon booleans,
healing, material transfer and USD I/O are not exposed. `sourceFaces` preserves
face association; it is not material/UV transfer.

## Ownership and failures

`Body`, `Curve`, and `Mesh` are noncopyable RAII structs. Destruction at scope exit
or explicit idempotent `close()` releases the corresponding native allocation.
Use `Body.clone()` for an independent deep copy, or `std.algorithm.mutation.move`
to transfer ownership. A closed/default handle reports an error on use.

Every modeling operation returns a new body. It does not replace its source in
place, even if the upstream call consumes inputs or modifies them on failure.
This includes Booleans, selected-edge fillets, transforms, shell and offset.
Selected topology is transferred to copies using SMLib's source-to-copy map.
Indices are local to one exact body and must be reacquired on a new result.

`Mesh.arrays()` copies arrays into D memory. Those arrays can outlive the native
mesh and source body. The low-level `DbMeshView` is borrowed until mesh destruction.
`cornerNormals.length == indices.length`, one normal per polygon corner.
`faceSizes` describes the flattened index stream. `sourceFaces` has one index per
polygon into the source body's face list (`uint.max` if unavailable).

The raw C API is in `native/usdbrep.h`; matching D declarations are in
`usdbrep.c`. Use it for explicit `@nogc` callers that manage handles themselves.
All exported status calls normalize upstream `SM_SUCCESS` (1000) to `DB_OK` (0),
clear output slots on failure, and catch C++ exceptions. The native failure code
and diagnostic are thread-local; destroy functions preserve diagnostics.
The high-level API throws `BrepException` with `status` and `kernelStatus`.
Bindings are `@system`; they do not claim D memory-safety for native kernel code.

All SMLib entry and body/curve destruction is serialized by one runtime mutex.
Initialization is serialized and the default context lives for the process.
This makes independent calls through this bridge serial, not parallel. Do not
mix it with direct concurrent `SmApi*` callers. Do not destroy a handle while
another thread uses it. Use separate worker processes for parallel jobs and
crash isolation: upstream `abort`, invalid native pointers and kernel crashes
cannot be converted into exceptions by this wrapper.

File reading and geometric validation remain subject to the upstream kernel's
[known issues](https://github.com/NVIDIA-Omniverse/usd-brep/blob/main/KNOWN_ISSUES.md).
`isManifold()` is a kernel classification, not a complete geometric validity proof.
The tessellator has documented cases where distance targets are exceeded; no
additional certified tolerance guarantee is made here. Surface blend continuity
does not guarantee the same continuity at every multi-edge corner patch.

## Verification

```sh
python3 tools/test.py --dmd /path/to/dmd-2.113.0 --ldc /path/to/ldc2-1.43.0
```

The complete headless wrapper suite checks the C header ABI, native contracts,
D contracts, example and a separate DUB consumer under **DMD 2.113.0 and LDC 1.43.0**. It writes a report
to `.build/verification.json` only after all checks pass. Contracts cover analytic
volume/area, preserved inputs, topology selection, failure outputs and diagnostics,
mesh lifetime and indexing, normals, transforms, fillets, shell/offset, sweeps,
native persistence, move-only ownership, and concurrent serialized calls.

This suite qualifies the wrapper's exposed operations; it does not run the full
upstream asset/GUI/USD test suites.

## Layout

```text
source/usdbrep/c.d       C ABI declarations, no C++ ABI exposed
source/usdbrep/package.d owned D API
native/usdbrep.h         C-compatible public contract
native/usdbrep.cpp       C++ ownership and kernel adapter
tools/bootstrap.py      pinned upstream fetch and verification
tools/build.py          headless native build
tools/test.py           complete wrapper checks with both pinned compilers
examples/modeling.d     Boolean and tessellation example
tests/                  native and D contracts
```

The build uses upstream's kernel source closure with graphics/debug draw disabled
and the standard allocator (no TBB allocator dependency). One missing include in
the pinned `SmApiImportExport.cpp` is supplied through compiler forced inclusion;
the upstream checkout is never patched.

## License

Wrapper code is Apache-2.0. USD BRep is Copyright (c) 2020-2026 NVIDIA CORPORATION
& AFFILIATES, Apache-2.0. See `LICENSE` and `THIRD_PARTY_NOTICES.md`. Upstream
tooling is not used or redistributed by this build. No artifacts or upstream
source files should be added to a wrapper release commit.

## Boundary topology snapshots

`Body.topology(chordHeight)` returns an owned, noncopyable `BoundaryTopology`.
Its `arrays()` method copies records and sampled edge paths into D memory.
Sampling stays in each edge's trimmed interval, including closed edges; budgets
are explicit and a partial result is never returned. Face loops retain oriented
edge-use multiplicity, including seams. Sampling is for display, not a certified
curve approximation or a geometric validity proof.

`Body.withComponentLabels(vertices, edges, faces)` stamps complete label tables on
a deep copy using the existing source-to-copy map. It does not change the input.
Labels occupy SMLib's persistent user-index pair; the reserved value 123456789
is rejected because the native file codec normalizes that sentinel to zero. They are caller-owned fields:
an application must preserve foreign values before claiming a private namespace.
The wrapper does not invent global IDs or infer correspondence across modeling
operations. `DbTopologyView` exposes local indices separately from persistent
labels. Source faces returned by tessellation are local face indices into this
snapshot; resolve their labels explicitly before storing component references.
