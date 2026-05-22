# HybridOctree_Hex — Kratos Implementation TODO

This document is the authoritative step-by-step implementation plan for integrating
the HybridOctree_Hex algorithm into KratosMultiphysics as a native meshing utility.

**Reference code**: `HybridOctree_Hex/` (see `doc/` for full documentation)
**Target**: a new Kratos application, e.g. `HexMeshingApplication`

Read `doc/00_overview.md` first for the full algorithm pipeline, then
`doc/01_data_structures.md` through `doc/09_performance_notes.md` for details on
every sub-system.

---

## Phase 0 — Repository setup

- [ ] **0.1** Create a new Kratos application skeleton:
  ```
  applications/HexMeshingApplication/
  ├── CMakeLists.txt
  ├── HexMeshingApplication.h / .cpp
  ├── custom_utilities/
  ├── custom_io/
  ├── python_scripts/
  └── tests/
  ```
- [ ] **0.2** Register the application in `KratosMultiphysics/applications/CMakeLists.txt`
  and in `python_scripts/application_launcher.py`.
- [ ] **0.3** Add the application to the CI matrix (`.github/workflows/`).
- [ ] **0.4** Write a minimal test that confirms the application loads without error.

---

## Phase 1 — Geometry utilities (pure C++, no Kratos dependency)

These functions are independent of any framework and should live in
`custom_utilities/hex_geometry.h`.  They are a direct re-implementation of the
reference code's free functions and macros, adapted to use Kratos array types.

- [ ] **1.1** Port distance utilities
  - `dist(v1, v2)` — squared distance between two 3D points (use `array_1d<double,3>`)
  - `dist(x, y, z, v2)`

- [ ] **1.2** Port triangle-triangle intersection test
  - `TriTriIntersect(p1,q1,r1, p2,q2,r2) → bool`
  - Internal helpers: `Coplanar`, `CounterClockwiseIntersection2D`, `Intersect2D`
  - Macros `ORIENT_2D`, `TRI_TRI_3D`, `CHECK_MIN_MAX`, `INTERSECTION_TEST_VERTEX`,
    `INTERSECTION_TEST_EDGE` can remain as `constexpr` inline helpers or macros.

- [ ] **1.3** Port ray-triangle intersection
  - `RayTriIntersect(a,b,c, origin, dir, intersection_point, alpha) → int`
  - Returns: `1` (hit), `0` (miss), `-1` (degenerate).

- [ ] **1.4** Port closest-point-on-triangle
  - `ClosestPointOnTri(a,b,c, p, closest) → double` (returns distance, writes closest point)

- [ ] **1.5** Port triangle area (Heron's formula)
  - `TriArea(a, b, c) → double` (takes side lengths)

- [ ] **1.6** Port dihedral angle computation
  - `DihedralAngle(edge_v0, edge_v1, face1_opposite, face2_opposite) → double`
  - Used in vertex curvature accumulation.

- [ ] **1.7** Port scaled Jacobian
  - `ScaledJacobian(p0..p7) → double` — minimum over 9 evaluation points
  - `ScaledJacobianGrad(p0..p7, minIdx[9]) → void` — classify 9 points for gradient

- [ ] **1.8** Port analytical Jacobian gradient
  - `AccumulateJacobianGradient(elem_nodes[8], grad[8][3]) → void`
  - This is the largest single function (~1200 LOC in reference), covering all 9
    evaluation points. It can be split into 9 sub-functions.

- [ ] **1.9** Write unit tests for each utility
  - Especially test `ScaledJacobian` against known unit-cube result (SJ = 1.0).
  - Test `TriTriIntersect` with edge cases (coplanar, touching).
  - Test `RayTriIntersect` with degenerate directions.

---

## Phase 2 — Octree data structure

Target file: `custom_utilities/hybrid_octree.h / .cpp`

The octree is a **linearised complete octree** stored as a bit array indexed by
`levelId[level] + z*levelRes[level]² + y*levelRes[level] + x`.

See `doc/02_octree_construction.md` for the full index arithmetic.

- [ ] **2.1** Define `HybridOctree` class with:
  ```cpp
  class HybridOctree {
      int mDepth;              // maximum refinement levels
      int mVoxelSize;          // 2^mDepth
      std::vector<bool> mNodeSubdivided;   // the flat bit array
      std::vector<int>  mGetLevel;         // level look-up per node id
      std::vector<int>  mLeafIds;          // leaf cell indices
      int mLeafCount;
      // bounding box in normalised coords:
      double mBoxLength;       // always 100.0 after normalisation
      double mStartPoint[3];   // always (0,0,0) after normalisation
      double mBoxLengthRatio;  // 100.0 / voxelSize
  };
  ```

- [ ] **2.2** Implement `levelId` and `levelRes` precomputed tables (port from `StaticVars.h`).

- [ ] **2.3** Implement `OctreeIdxToXyz(id, level, x, y, z)`.

- [ ] **2.4** Implement `Child(parentId, level, childIndex) → int`.

- [ ] **2.5** Implement `RefineBrothers(id, level, siblings[8]) → void`.

- [ ] **2.6** Implement `Initialize(depth)`:
  - Resize `mNodeSubdivided` to `levelId[depth+1]`.
  - Resize `mGetLevel` and fill level lookup.
  - Initialize `mLeafIds` with root node only.

- [ ] **2.7** Replace `cutArray` / `leafNum` pattern with a clean `std::vector<int> mLeafIds`
  that is rebuilt by filtering `mNodeSubdivided` after each balancing pass.

---

## Phase 3 — Surface mesh input and curvature

Target: `custom_io/raw_surface_reader.h / .cpp` and
`custom_utilities/surface_curvature.h / .cpp`

- [ ] **3.1** Implement `.raw` surface mesh reader (see `doc/07_io_formats.md`).
  Output: vectors of 3D vertex positions and triangles (as index triples).
  In Kratos terms: populate a `ModelPart` with `Element` of type `Triangle3D3`.

- [ ] **3.2** Implement bounding-box normalisation to `[0,100]^3` — identical to
  `ReadRawData` in the reference code.  Store `mBOX_LENGTH`, `mSTART_POINT`.

- [ ] **3.3** Implement per-vertex curvature computation:
  - For every pair of triangles sharing an edge, compute dihedral angle.
  - Accumulate `(angle - π)²` at the shared edge's two vertices.
  - Store as a `NodalData` variable `CURVATURE` or similar.

- [ ] **3.4** Build per-level triangle lists (port `GetCellValue`):
  - Curvature criterion: `refineTri[level]` for curvature thresholds
    `C_THRES = {0, 0, 0.4, 0.8, 1.6}`.
  - Thickness criterion: pairwise ray-cast between triangle centroids, push to
    `refineTri[level]` if `thickness < H_THRES[level] = {16, 8, 4, 2, 1}`.
  - Note: pairwise thickness is O(N²). For large meshes this should be replaced
    with a spatial acceleration structure (see Phase 9).

---

## Phase 4 — Octree construction

Target: `custom_utilities/hybrid_octree.cpp` (methods added to `HybridOctree`)

- [ ] **4.1** Implement `ComputeCellValue(octreeId, level)`:
  - Given a leaf cell, check whether it intersects any triangle in `refineTri[level]`.
  - Intersection test: expand cell to a hex, test against triangle using the
    `TriTriIntersect` utility from Phase 1.
  - If intersection found: mark cell as subdivided, push 8 children as new leaves.

- [ ] **4.2** Implement `ConstructOctree(surfaceMesh, refineTri, refineTriPt)`:
  ```
  GetCellValue()        → call ComputeCellValue for each leaf at each level
  StrongBalancedOctree() → enforce 2:1 balance
  ```

- [ ] **4.3** Implement `StrongBalancedOctree()`:
  - Port the algorithm from `HexGen.cpp:1320`.
  - At each 8-cell corner, find max level.
  - If any cell at that corner has level < max-1, subdivide it (all siblings).
  - Repeat until no unbalanced nodes.
  - Key data structure: `preVecEightCell[x][y][z]` mapping grid corners to
    the list of leaf cells meeting there.

- [ ] **4.4** Serialise octree to VTK/MDPA for checkpoint/restart (optional).

---

## Phase 5 — Element-face adjacency

Target: `custom_utilities/octree_face_adjacency.h / .cpp`

- [ ] **5.1** Define face convention (see `doc/01_data_structures.md`):
  - Face 0 = bottom {0,1,2,3}, Face 1 = front {0,1,5,4}, Face 2 = left {0,3,7,4},
    Face 3 = right {1,2,6,5}, Face 4 = back {3,2,6,7}, Face 5 = top {4,5,6,7}.

- [ ] **5.2** Implement `BuildFaceAdjacency(octreeMesh, leafCount)`:
  - Port `InitiateElementValence` from `HexGen.cpp:4455`.
  - Output: `elementValence[i][f][k]`, `elementValenceNumber[i][f]`.
  - **Performance improvement over reference**: sort faces by a canonical key
    (tuple of 4 sorted vertex indices) and use a hash map to match pairs in O(n)
    rather than the reference O(n²) scan.

- [ ] **5.3** Write unit test: a 2×2×2 regular octree should produce 8 cells each with
  6 face-neighbours of valence 1.

---

## Phase 6 — Dual hex mesh extraction

Target: `custom_utilities/dual_hex_extractor.h / .cpp`

This is the most complex stage.  See `doc/03_dual_mesh_extraction.md` and
`doc/04_templates.md`.

- [ ] **6.1** Port the `StaticVars.h` template index tables:
  - `fId[6][4]`, `fIdC[6][4]` — face corner indices
  - `t1Id[2][13][8]` — 13-element template
  - `t2Id[2][4][8]`, `t22Id[2][4][8]` — 4-element templates
  - `t3Id[2][3][8]`, `t32Id[2][3][8]`, `t33Id[2][3][8]`, `t34Id[2][3][8]` — 3-element templates
  - `t4Id[2][5][8]`, `t42Id[2][5][8]`, `t43Id[2][5][8]`, `t44Id[2][5][8]` — 5-element templates
  - `pSId[6][2]`, `pS2Id[6][2]` — adjacent face indices
  - `idTransform[8]`, `adjP[8][3]`, `towardOutside[8][8][8]`
  - `refinementOnce[8][8]`, `pointOnSurf[146][3]`
  Place these in `custom_utilities/octree_static_tables.h`.

- [ ] **6.2** Implement dual node placement:
  - `CentroidsArray` = vector of centroids of all `leafCount` octree cells.

- [ ] **6.3** Implement irregular-vertex detection:
  - Find octree grid vertices shared by cells of different sizes.
  - These require the 13-element template.
  - Port `collectNum` logic from `DualFullHexMeshExtraction`.

- [ ] **6.4** Implement regular template (1 hex per 8-cell star):
  - Condition: all six faces of cell `i` have `valence == 1` and their
    opposite-face valences are also 1.
  - Identify the 8 cells in the star, collect their centroids as the 8 hex corners.

- [ ] **6.5** Implement 13-element template:
  - Condition: `elementValenceNumber[i][f] == 4` for some face `f`.
  - Compute the 32 auxiliary points `p[0..31]` using the formulae from
    `HexGen.cpp:1669–1728`.
  - Instantiate 13 hexes using `t1Id[stepI][k]` for `k = 0..12`.
  - Remove the corresponding entry from `collectNum`.

- [ ] **6.6** Implement 4-element sub-templates (`t2Id`, `t22Id`):
  - Triggered by adjacent-face conditions after a 13-element block.
  - Compute 16 auxiliary points `p16[0..15]`.
  - Instantiate 4 hexes using `t2Id[stepI][k]` for `k = 0..3`.

- [ ] **6.7** Implement 3-element sub-templates (`t3Id`, `t32Id`, `t33Id`, `t34Id`).

- [ ] **6.8** Implement 5-element sub-templates (`t4Id`, `t42Id`, `t43Id`, `t44Id`).

- [ ] **6.9** Implement vertex deduplication:
  - **Replace O(n²) scan** with a `std::unordered_map` keyed on a
    triplet of double values rounded to the precision `DIST_THRES`.
  - Or: since dual vertices lie on a known rational grid, use integer keys.

- [ ] **6.10** Write unit tests:
  - Single-level 4×4×4 octree → all cells should produce regular 1-element hexes.
  - 2-level octree with one refined cell → verify the correct template is selected.

---

## Phase 7 — Interior extraction

Target: `custom_utilities/hex_interior_extractor.h / .cpp`

See `doc/05_interior_extraction.md`.

- [ ] **7.1** Implement signed-distance computation for each hex vertex:
  - Ray-cast using `RayTriIntersect` from Phase 1.
  - Randomise ray direction to avoid degenerate configurations.
  - Compute closest-triangle distance using `ClosestPointOnTri` from Phase 1.

- [ ] **7.2** Implement hex keep/reject filter:
  - Keep hex if: `outsideCount < 3` AND `minOutsideDist + OUT_IN_RATIO * maxInsideDist >= 0`.

- [ ] **7.3** Implement non-manifold topology repair:
  - Extract boundary faces.
  - Check manifold condition using 146 probe directions (`pointOnSurf` table).
  - Iteratively remove the least-connected degenerate hex.
  - **Performance improvement**: build a half-edge or face-adjacency structure
    instead of the repeated linear scans in the reference code.

- [ ] **7.4** Write unit tests:
  - All vertices inside a sphere → all hexes kept.
  - All vertices outside → all hexes rejected.
  - Mixed → correct count kept.

---

## Phase 8 — Surface projection and Jacobian optimisation

Target: `custom_utilities/jacobian_optimizer.h / .cpp`

See `doc/06_jacobian_projection.md`.

- [ ] **8.1** Implement boundary face and boundary vertex identification.

- [ ] **8.2** Implement vertex split (inner vs surface copies).

- [ ] **8.3** Implement the flat index mapping `aE[element][corner]`.

- [ ] **8.4** Implement Jacobian gradient accumulation:
  - Port the analytical gradient formulae for all 9 evaluation points.
  - Each hex corner's gradient is the sum of contributions from all elements
    sharing that corner.

- [ ] **8.5** Implement drag gradient (surface vertices pulled toward isosurface):
  - For each surface vertex: find closest triangle (see Phase 9 for acceleration).
  - Gradient contribution = `(currentPos - closestPoint)`.

- [ ] **8.6** Implement gradient descent update step:
  ```
  position -= LEARNING_RATE * gradient
  ```

- [ ] **8.7** Implement Laplacian smoothing pass:
  - Inner vertices: average of inner neighbours, accepted if Jacobian improves.
  - Surface vertices: averaged then projected, accepted if Jacobian improves.

- [ ] **8.8** Implement convergence check and `ELEM_THRES` tightening:
  - Count bad elements (Sj ≤ ELEM_THRES).
  - Measure maximum surface vertex distance to surface.
  - Tighten threshold when both criteria are met.

- [ ] **8.9** Expose `maxIterations` and `LEARNING_RATE` as Python-settable parameters.

- [ ] **8.10** Write unit tests:
  - Sphere mesh with good initial quality → verify SJ improves after optimisation.
  - Check that no inversions are introduced during optimisation.

---

## Phase 9 — Performance improvements (strongly recommended)

The reference code has several O(n²) algorithms that become impractical for large
meshes (> 100k elements).  These should be replaced before production use.

- [ ] **9.1** Replace O(n²) vertex deduplication (Phase 6.9) with hash-map.
  Estimated speedup: 100× for 100k elements.

- [ ] **9.2** Replace O(n²) face adjacency building (Phase 5.2) with sort+scan:
  - Represent each face as a sorted 4-tuple of vertex indices → use as hash key.
  - Build a hash map from face key → (element, local face index).
  - Single pass to pair faces.
  Estimated speedup: 50× for 100k elements.

- [ ] **9.3** Build a BVH or KD-tree over the input triangles:
  - Used in: thickness computation (Phase 3.4), signed-distance (Phase 7.1),
    closest-triangle search (Phase 8.5).
  - Kratos has `SpatialSearch` utilities that can be used here.
  Estimated speedup: 1000× for closest-triangle queries.

- [ ] **9.4** Parallelise octree cell classification (Phase 4.1) with OpenMP.
  - Cells are independent; thread-safe write to `mNodeSubdivided` (bit-level
    atomics or per-thread queues).

- [ ] **9.5** Parallelise Jacobian gradient accumulation (Phase 8.4) with OpenMP.
  - Use `#pragma omp parallel for reduction(+: gradient)`.

- [ ] **9.6** Parallelise signed-distance computation (Phase 7.1) with OpenMP.

---

## Phase 10 — Kratos integration

- [ ] **10.1** Define Kratos variables:
  - `CURVATURE` (nodal double) — per-vertex curvature from Phase 3.
  - `SCALED_JACOBIAN` (elemental double) — hex quality metric.
  - `INSIDE_DOMAIN` (nodal bool) — inside/outside flag.

- [ ] **10.2** Expose the full pipeline as a `Process`:
  ```python
  class HexMeshingProcess(Process):
      def __init__(self, model, settings):
          ...
      def Execute(self):
          # Stage 0: read surface mesh
          # Stage 1: build octree
          # Stage 2: extract dual hex mesh
          # Stage 3: filter interior
          # Stage 4: project + optimise Jacobian
  ```

- [ ] **10.3** Accept input from a Kratos `ModelPart` containing a triangular surface mesh
  (instead of reading a `.raw` file).  This allows HexMeshingApplication to be
  chained with other meshing or geometry utilities.

- [ ] **10.4** Write the resulting hex mesh into a Kratos `ModelPart`:
  - Node positions in world coordinates.
  - `Element` objects of type `Hexahedra3D8`.
  - Store `SCALED_JACOBIAN` as elemental output for post-processing.

- [ ] **10.5** Add Python bindings using pybind11:
  ```python
  import KratosMultiphysics.HexMeshingApplication as HexMesh
  process = HexMesh.HexMeshingProcess(model, params)
  process.Execute()
  ```

- [ ] **10.6** Implement a JSON parameter schema (Kratos convention):
  ```json
  {
      "model_part_name": "Surface",
      "output_model_part_name": "HexMesh",
      "octree_depth": 10,
      "curvature_thresholds": [0, 0, 0.4, 0.8, 1.6],
      "thickness_thresholds": [16, 8, 4, 2, 1],
      "jacobian_learning_rate": 5e-4,
      "jacobian_max_iterations": 100000,
      "out_in_ratio": 0.15
  }
  ```

- [ ] **10.7** Add VTK output process for intermediate stages (octree, dual mesh, etc.)
  using Kratos' `VtkOutputProcess`.

---

## Phase 11 — Validation and testing

- [ ] **11.1** Reproduce the benchmark table from the paper (see `README.md`):
  - Run on the 100+ test models in `input boundaries/`.
  - Verify element counts and minimum SJ within 5% of published values.

- [ ] **11.2** Regression tests:
  - `bone_tri.raw` (small: 8k elements) — fast test for CI.
  - `bunny_tri.raw` (medium: 20k elements) — standard regression.
  - `armadillo_tri.raw` (large: 280k elements) — performance regression.

- [ ] **11.3** Edge case tests:
  - Cube (analytical SJ should be 1.0 everywhere).
  - Sphere (smooth curvature, verify no refinement artifacts).
  - Thin plate (high-thickness-criterion refinement).
  - Object with holes (verify topological repair handles them).

- [ ] **11.4** Verify output is a valid hex mesh:
  - No inverted Jacobians (SJ > 0 for all elements).
  - No duplicate vertices.
  - No self-intersecting elements.
  - Boundary matches input surface within tolerance.

---

## Phase 12 — Documentation

- [ ] **12.1** Write a Kratos application README following the standard template.
- [ ] **12.2** Write a `how_to_use.md` tutorial with a minimal Python example.
- [ ] **12.3** Add doxygen comments to all public classes and methods.
- [ ] **12.4** Document the parameter JSON schema with description and valid ranges.
- [ ] **12.5** Add a comparison section showing SJ distribution histograms before and
  after optimisation.

---

## Implementation order (recommended)

```
Phase 0  →  Phase 1  →  Phase 2  →  Phase 3
    ↓
Phase 4  →  Phase 5  →  Phase 6
    ↓
Phase 7  →  Phase 8
    ↓
Phase 9 (parallelism/acceleration, can be done incrementally)
    ↓
Phase 10 (Kratos integration)
    ↓
Phase 11 (validation)
    ↓
Phase 12 (documentation)
```

Phases 1–8 can be developed and tested **without** any Kratos dependency, using
standalone C++ executables.  Only Phase 10 introduces Kratos coupling.

---

## Key implementation decisions to make before starting

1. **Octree depth**: hardcoded to 10 in reference (1024³ finest grid).
   Make this a runtime parameter and ensure memory scales gracefully.

2. **Vertex deduplication strategy**: the reference uses O(n²) comparison.
   Use integer grid keys from the start (Phase 6.9 must precede Phase 6.3–6.8).

3. **Parallelism boundary**: decide which Kratos threading model to use
   (OpenMP, TBB, or std::thread). OpenMP is the Kratos default.

4. **Memory model**: the reference uses raw `new[]` arrays.  In Kratos, prefer
   `std::vector` and Kratos' own pool allocators.

5. **Closest-triangle acceleration**: mandatory for production use.
   Build the BVH (Phase 9.3) before implementing Phase 7 and Phase 8.
```
