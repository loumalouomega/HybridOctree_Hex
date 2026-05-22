# Octree Construction

## Entry points

```
InitializeOctree(inputFileName, outputFileName)
    └── ReadRawData(...)        // parse surface mesh, normalise, compute curvature
ConstructOctree()
    ├── GetCellValue()          // classify triangles → refinement level
    └── StrongBalancedOctree() // adaptive subdivision + 2:1 balance
OutputOctree(fileName)         // serialise leaf cells to VTK
ReadOctree(fileName)           // reload previously saved octree
```

---

## Stage 0: Surface mesh reading and normalisation (`ReadRawData`)

### Input format (`model.raw`)
```
<numPoints> <numElements>
x0 y0 z0
x1 y1 z1
...
i0 j0 k0
i1 j1 k1
...
```
All triangles are zero-indexed.

### Normalisation
1. Compute axis-aligned bounding box `[box[j][0], box[j][1]]` for j∈{0,1,2}.
2. `BOX_LENGTH = max(box[0][1]-box[0][0], box[1][1]-box[1][0], box[2][1]-box[2][0])`.
3. `START_POINT[j] = 0.5*(box[j][0]+box[j][1] - BOX_LENGTH)` — centred bounding box.
4. Translate and scale every vertex: `v[i][j] = (v[i][j] - START_POINT[j]) * 100 / BOX_LENGTH`.
   After this step the mesh sits inside `[0, 100]^3`.
5. Reset `START_POINT = (0,0,0)`, `BOX_LENGTH = 100`, `BOX_LENGTH_RATIO = 100 / voxelSize`.

### Per-vertex curvature (`r[i]`)
For each pair of triangles sharing an edge:
1. Find the shared edge and the two opposite vertices.
2. Compute the dihedral angle `θ` between the two face normals.
3. Accumulate `r[vertex] += (θ - π)²` for both endpoints of the shared edge.

High `r[i]` values indicate a sharp corner or crease in the surface.

---

## Stage 1a: Refinement classification (`GetCellValue`)

`GetCellValue` pre-selects which surface triangles require fine octree cells and
at what level.  Two criteria drive refinement:

### Curvature criterion
For every vertex `v` of triangle `t`:
- If `r[v] > C_THRES[n]`, push `(t, v)` into `refineTri{n}` / `refineTriPt{n}`.

`C_THRES = {0, 0, 0.4, 0.8, 1.6}` for levels 0..4.
Levels 0 and 1 have threshold 0, meaning every surface triangle enters at least those lists.

### Thickness criterion
For every pair of triangles `(i, j)` with `i < j`:
1. Compute the unit normal `dir` and centroid `center` of triangle `i`.
2. Ray-cast `center + t*dir` against triangle `j`.
3. If they intersect at parameter `t_intersect`:
   - `len = max(|dir_x|, |dir_y|, |dir_z|) * |t_intersect|` (approximate thickness in voxel units).
   - If `len < H_THRES[n]`, push both triangles into `refineTri{n}`.

`H_THRES = {16, 8, 4, 2, 1}` for levels 0..4.
This ensures thin walls or tubes get enough refinement layers to be properly captured.

---

## Stage 1b: Adaptive octree subdivision (`ComputeCellValue`)

`ComputeCellValue(octreeId, level)` decides whether an octree cell must be
refined.  An octree cell at level `level` with grid position `(x,y,z)` is marked
for subdivision when any triangle in the relevant `refineTri{level}` list intersects
or lies sufficiently close to it.

Intersection test: the cell is tested against each candidate triangle using the
Devillers–Guigue triangle-triangle test (`Intersect(p1,q1,r1,p2,q2,r2)`) after
expanding the cell to a triangle made from its corners.  The curvature-radius of
high-curvature vertices (`CELL_DETECT` factor) further enlarges the test region.

When a cell is marked for refinement, all eight of its children become new leaves.

---

## Stage 1c: 2:1 strong-balance enforcement (`StrongBalancedOctree`)

The dual hex construction requires that no two adjacent leaf cells differ by more
than one refinement level (the 2:1 balance condition).

### Algorithm (recursive until convergence)
```
unbalancedNode = 0

For each leaf cell L:
    Collect the eight octree vertices (grid corners) of L.
    For each corner, record all leaves sharing that corner in preVecEightCell[x][y][z].

For each leaf cell L:
    corner_0 of L has 8 cells sharing it (if fully internal).
    Find the maximum level among those 8 cells → level_max.
    For each cell C sharing that corner with level < level_max - 1:
        Mark C as subdivided (octreeArray[C] = true).
        RefineBrothers(C) — mark all 8 siblings as needing subdivision.
        For each sibling S: push all 8 children of S into cutArray.
        unbalancedNode++

Remove from cutArray all entries where octreeArray[entry] == true (already subdivided).
Update leafNum.

If unbalancedNode > 0: recurse (call StrongBalancedOctree again).
```

`RefineBrothers` computes the parent of `octreeId` in the grid and explicitly marks
all 8 children of that parent as needing subdivision:
```cpp
x_parent = x / 2 * 2;   y_parent = y / 2 * 2;   z_parent = z / 2 * 2;
octreeIdx[0..7] = {(x,y,z), (x+1,y,z), (x,y+1,z), (x+1,y+1,z),
                   (x,y,z+1), (x+1,y,z+1), (x,y+1,z+1), (x+1,y+1,z+1)}
```

---

## Stage 1d: Octree serialisation (`OutputOctree`)

The leaf cells are converted to hex elements (one hex per leaf cell, axis-aligned)
and stored in `octreeMesh`.  Shared vertices are deduplicated by an O(n²) scan.

The VTK file (`octree.vtk`) stores hexahedral elements with vertex positions
in world coordinates.

---

## Index arithmetic helpers

### `OctreeidxToXYZ(octreeId, x, y, z, level)`
```
idx = octreeId - levelId[level]
lRes = levelRes[level]
x = idx % lRes
y = (idx / lRes) % lRes
z = idx / (lRes * lRes)
```

### `Child(octreeId, level, i)` — child node index
Given parent at `(x, y, z)` in level `level`, child `i` in `level+1` is:
```
child_x = 2*x + (i & 1)
child_y = 2*y + ((i >> 1) & 1)   -- note: children 2 and 3 swap x/y
child_z = 2*z + ((i >> 2) & 1)
child_id = levelId[level+1] + child_z * lRes2 + child_y * lRes + child_x
```
The actual case switch in the code maps `i ∈ {0..7}` to specific `(dx,dy,dz)` offsets:
```
i=0 → (+0, +0, +0)    i=1 → (+1, +0, +0)
i=2 → (+0, +1, +0)    i=3 → (+1, +1, +0)
i=4 → (+0, +0, +1)    i=5 → (+1, +0, +1)
i=6 → (+0, +1, +1)    i=7 → (+1, +1, +1)
```
