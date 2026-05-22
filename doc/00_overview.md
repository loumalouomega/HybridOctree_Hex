# HybridOctree_Hex — Algorithm Overview

## Reference

> Tong, H., Halilaj, E., & Zhang, Y. J. (2024).
> **HybridOctree_Hex: Hybrid octree-based adaptive all-hexahedral mesh generation with Jacobian control.**
> *Journal of Computational Science*, 78, 102278.
> DOI: [10.1016/j.jocs.2024.102278](https://doi.org/10.1016/j.jocs.2024.102278)

---

## What this software does

Given a closed, orientable triangular surface mesh, HybridOctree_Hex produces an
all-hexahedral (hex) volumetric mesh of the enclosed region.  Every hex element
has **positive scaled Jacobian ≥ 0.53** in all published benchmarks.

The output is an **adaptive** mesh: regions of high surface curvature or thin
features are meshed more finely, while flat interior regions use coarser elements.
Transition between refinement levels is handled by a library of hand-crafted hex
templates so that no pyramids, prisms, or tetrahedra appear anywhere.

---

## Pipeline at a Glance

```
 Input triangular mesh  (model.raw)
          │
          ▼
 ┌─────────────────────────────────┐
 │  Stage 0 – Initialization       │
 │  • Read & normalize surface mesh │
 │  • Compute per-vertex curvature  │
 │  • Compute local thickness       │
 └───────────────┬─────────────────┘
                 │
                 ▼
 ┌─────────────────────────────────┐
 │  Stage 1 – Octree construction  │
 │  • Mark surface-intersecting     │
 │    cells for refinement          │
 │  • Multi-level curvature/        │
 │    thickness thresholds          │
 │  • Enforce 2:1 strong balance    │
 └───────────────┬─────────────────┘
                 │
                 ▼
 ┌─────────────────────────────────┐
 │  Stage 2 – Dual full hex mesh   │
 │  • Place dual node at each      │
 │    octree leaf centroid          │
 │  • Select template by face-     │
 │    adjacency valence             │
 │  • Apply 1 / 4 / 3 / 5 / 13    │
 │    element templates             │
 └───────────────┬─────────────────┘
                 │
                 ▼
 ┌─────────────────────────────────┐
 │  Stage 3 – Interior extraction  │
 │  • Ray-cast inside/outside test  │
 │    for every hex vertex          │
 │  • Keep hexes with ≤ 2 outside  │
 │    vertices                      │
 │  • Remove non-manifold elements  │
 └───────────────┬─────────────────┘
                 │
                 ▼
 ┌─────────────────────────────────┐
 │  Stage 4 – Surface projection + │
 │            Jacobian control      │
 │  • Identify boundary hex faces   │
 │  • Split boundary vertices into  │
 │    "inner" and "projected" copies│
 │  • Gradient-descent optimisation │
 │    maximises scaled Jacobian     │
 │  • Laplacian smoothing           │
 │  • Project surface nodes to      │
 │    nearest triangle              │
 └───────────────┬─────────────────┘
                 │
                 ▼
 Output hex mesh  (projHex.vtk)
```

---

## Coordinate system

The surface mesh is read and immediately normalised to a 100-unit cube `[0, 100]^3`.
All internal computations (octree levels, template geometry, Jacobian optimisation)
are performed in this normalised space.  The VTK output files are written back to
original world coordinates using the stored `BOX_LENGTH_RATIO` and `START_POINT`.

---

## Files

| File | Purpose |
|---|---|
| `Main.cpp` | Entry point, pipeline driver |
| `HexGen.h / HexGen.cpp` | Core algorithm implementation (~4 500 LOC) |
| `Mesh.h / Mesh.cpp` | Minimal mesh container + VTK/RAW I/O |
| `Initialization.h` | Compile-time constants, geometric macros |
| `StaticVars.h` | Pre-computed lookup tables (template indices, adjacency) |

---

## Key constants (`Initialization.h`)

| Constant | Value | Meaning |
|---|---|---|
| `VOXEL_SIZE` | 10 | Octree depth (2^10 = 1024 finest cells/axis) |
| `C_THRES[5]` | {0, 0, 0.4, 0.8, 1.6} | Curvature thresholds per refinement level |
| `H_THRES[5]` | {16, 8, 4, 2, 1} | Thickness thresholds per level (voxel units) |
| `OUT_IN_RATIO` | 0.15 | Max outside/inside signed-distance ratio for keeping a hex |
| `DIST_THRES` | 1e-12 | Point coincidence threshold |
| `COS_THRES` | 1e-2 | Cos-angle threshold for manifold detection |
| `ELEM_THRES` | 0.01 | Initial scaled Jacobian threshold (tightened during optimisation) |
| `SMOOTH_EPOCH` | 1 | Laplacian smoothing passes per update |
| `UPDATE_EVERY` | 1000 | Gradient descent iterations between progress checks |
| `LEARNING_RATE` | 5e-4 | Step size for Jacobian gradient descent |
