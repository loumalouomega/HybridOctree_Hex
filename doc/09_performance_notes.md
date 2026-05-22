# Performance Notes and Bottlenecks

## Time breakdown (from `Main.cpp`)

The code measures and prints timing for each of the four main stages.

| Stage | Typical relative cost |
|---|---|
| Read + curvature compute | < 1% |
| Octree construction | ~5% |
| Dual mesh extraction | ~20% |
| Interior extraction + topology repair | ~5% |
| Surface projection + Jacobian optimisation | ~70% |

---

## Known algorithmic bottlenecks

### 1. Vertex deduplication in dual mesh extraction — O(n²)
Every new vertex is compared against all existing vertices in a linear scan.
For meshes with hundreds of thousands of elements this is the dominant cost within
stage 2.

**Alternative**: spatial hash map keyed on normalised integer grid coordinates.
Since all dual vertices lie on a known grid, integer keys can be computed directly.

### 2. Closest-triangle search in projection — O(sPIdx × triMesh.eNum)
Every surface vertex is compared against every input triangle at every `UPDATE_EVERY`
step.  For 50 000 surface vertices and 200 000 input triangles this is 10^10 operations
per cycle.

**Alternative**: BVH / KD-tree over input triangles.

### 3. Face-adjacency construction (`InitiateElementValence`) — O(n²)
All pairs of octree leaf cells are compared to find shared faces.

**Alternative**: sort faces by a canonical key (sorted vertex index tuple), then
scan once for matches.

### 4. Ray-casting inside/outside test — O(hexVerts × triMesh.eNum)
Brute-force ray-surface intersection check for every hex vertex.

**Alternative**: BVH / KD-tree over triangles; or hierarchical point-in-octree test
(check which octree cell the vertex lands in, propagate inside/outside from the octree
root using the surface intersection information already computed during octree build).

### 5. Gradient descent convergence
`UPDATE_EVERY = 1000` means the progress check fires rarely.  The learning rate
`5e-4` is fixed and may be sub-optimal for different mesh sizes.

---

## Memory usage

The code allocates several large arrays:
- `octreeArray`: `levelId[octreeDepth+1]` booleans ≈ `(8^(depth+1)-1)/7` bits.
  For depth 10: ≈ 1.2 × 10^9 bits ≈ 150 MB.
- `cutArray`, `cutArray1`: up to `MAX_NUM = 10^8` ints ≈ 400 MB each.
- `preVecEightCell` in `StrongBalancedOctree`: `(voxelSize+1)^3` vectors — at
  depth 10 this is `1025^3 ≈ 10^9` vector objects before any elements, which is
  infeasible.  In practice the octree is sparse and this 3D array is only partially
  filled.

---

## Parallelism opportunities

The reference code is single-threaded.  Parallel opportunities:
- Octree cell classification: each cell can be checked independently.
- Jacobian gradient accumulation: per-element contributions can be accumulated
  in parallel with atomic adds or per-thread accumulators.
- Closest-triangle search: embarrassingly parallel per surface vertex.

---

## Numerical precision

- `DIST_THRES = 1e-12` is used for point coincidence (squared distance).
  Actual coincidence threshold is `1e-6` in normalised coordinates → `1e-6 * BOX_LENGTH_RATIO`
  in world coordinates.
- `COS_THRES = 1e-2` in manifold check is intentionally slightly above zero to absorb
  floating-point error in the normal computation.
- The Jacobian gradient formulae assume double precision.  Mixed precision would
  require re-deriving the analytical gradients.
