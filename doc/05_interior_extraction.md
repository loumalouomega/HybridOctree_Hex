# Interior Extraction and Topology Repair

## Entry point: `RemoveOutsideElement(fileName)`

After `DualFullHexMeshExtraction` the mesh covers the entire bounding box.
This stage retains only the hexes that are inside or straddling the input surface,
and removes any topologically degenerate elements.

Output is written to `dualHex.vtk` and also stored back in `octreeMesh`.

---

## Step 1 — Signed distance computation for every hex vertex

For every vertex `v` of `hexMesh`:

### Inside/outside test (ray casting)
1. Generate a random direction `dir` avoiding near-zero components (prevents degenerate
   intersections with axis-aligned faces).
2. Count intersections of the ray `v + t*dir` with the triangular surface mesh.
   Each intersection with `α > 0` flips the inside/outside flag.
3. If any intersection returns `-1` (ray is coplanar with a triangle), regenerate `dir`
   and restart.

### Signed distance
```
deletePoint[v] = min over all triangles of  PointToTri(tri, v)
```
If `v` is outside, negate: `deletePoint[v] = -deletePoint[v]`.

---

## Step 2 — Keep/reject elements

For each hex element `e`:
- Count the number of outside vertices `k` (those with `deletePoint[vertex] < 0`).
- Track the maximum positive signed distance `tmp[0]` and minimum negative
  signed distance `tmp[1]`.

**Keep condition:**
```
k < 3   AND   tmp[1] + OUT_IN_RATIO * tmp[0] >= 0
```
`OUT_IN_RATIO = 0.15`.

This means: accept hexes with at most 2 outside corners, and only if those outside
corners are not too far out relative to how deep the deepest inside corner sits.
This admits elements that straddle the surface boundary, discarding wholly outside
elements or elements where the outside excursion is too large.

Accepted hexes are copied into `octreeMesh`.

---

## Step 3 — Non-manifold element removal

The code detects and removes hexes that create non-manifold configurations —
specifically hexes with a boundary face that looks outward but is geometrically
invalid.

### Surface face extraction
All boundary faces (faces not shared with any other hex) are collected in `face[]`.
A face is identified by its 4 vertex indices.

### Manifold check per boundary vertex
For each vertex `n0` on a boundary face, the code tests whether the set of outward
normals from all boundary faces meeting at `n0` spans the full sphere.  This is done
using 146 probe directions (`pointOnSurf`) sampled roughly uniformly on the unit sphere:

```
ck[n0][k] = true initially
For each boundary face touching n0:
    compute outward normal of the face
    for each probe direction d[k]:
        if DOT(outward_normal, d[k]) < COS_THRES * |outward_normal|:
            ck[n0][k] = false
```

If **all** 146 directions are blocked at vertex `n0` (`ck[n0][k] == false` for all `k`),
the vertex is "star-shaped from every direction" — it is surrounded by faces, meaning
it is a legitimate interior vertex.  If some direction `k` remains `true`, the vertex
is on the manifold boundary.

A vertex for which no probe direction remains true on any of its boundary faces is
degenerate (non-manifold).  The hex containing it is a candidate for removal.

### Removal strategy
Among all degenerate hexes, the one with the **fewest neighbours** (`minF`) is removed
first.  Its boundary faces are re-exposed and added back to the face list.  The process
repeats until no degenerate vertex remains.

---

## Step 4 — Re-index and copy back

After deletion the surviving hexes are re-indexed into `hexMesh` (deduplicating
vertices), then copied back to `octreeMesh`.

---

## Data structures used

| Structure | Purpose |
|---|---|
| `deletePoint[v]` | signed distance of vertex `v` to surface |
| `face[][5]` | boundary faces: 4 corner indices + owning element index |
| `ck[v][146]` | probe-direction occupancy per boundary vertex |
| `deleteElement[i]` | whether hex `i` is marked for deletion |
| `toBeDelete` | scratch list of face indices to erase |

---

## `PointToTri(a, b, c, p, q, currMin)` — closest-point-on-triangle

1. Compute foot of perpendicular from `p` to the plane of `(a,b,c)`.
2. If the foot lies inside the triangle (barycentric test), return the perpendicular
   distance.
3. Otherwise, find the closest point on the three edges and three vertices and return
   that distance.  The closest point is written to `q`.

Early exit: if `|perpendicular distance| >= currMin`, skip the full computation.

---

## `Intersect(a, b, c, p, dir, e, alpha)` — ray-triangle intersection

Given triangle `(a,b,c)`, origin `p`, direction `dir`:
1. Compute the plane equation `A*x + B*y + C*z + D = 0`.
2. Solve for parameter `alpha` such that `p + alpha*dir` lies on the plane.
3. Check whether the intersection point lies inside the triangle using barycentric
   coordinates (cross-product formulation).
4. Returns: `1` (hit inside), `0` (hit outside triangle), `-1` (parallel / degenerate).
