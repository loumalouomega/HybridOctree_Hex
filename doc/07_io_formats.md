# Input / Output File Formats

## Input: triangular surface mesh (`.raw`)

```
<numPoints> <numElements>
<x0> <y0> <z0>
<x1> <y1> <z1>
...
<i0> <j0> <k0>
<i1> <j1> <k1>
...
```

- First line: integer count of vertices and triangles.
- Next `numPoints` lines: vertex coordinates (floating point, space-separated).
- Next `numElements` lines: triangle vertex indices (zero-based integers).

The mesh must be:
- Closed (water-tight) — no boundary edges.
- Orientable (consistent winding order so the inside/outside test is reliable).

The code does NOT validate these requirements; a defective input mesh will produce
incorrect or degenerate output without an error message.

Example (4-vertex tetrahedron):
```
4 4
0.0 0.0 0.0
1.0 0.0 0.0
0.5 0.866 0.0
0.5 0.288 0.816
0 1 2
0 1 3
1 2 3
0 2 3
```

---

## Intermediate outputs (VTK unstructured grid, ASCII)

### `modifiedTri.vtk` — annotated surface mesh
After normalisation.  Each vertex carries a `curvature` scalar attribute
(the `r[i]` value used to drive octree refinement).

```
# vtk DataFile Version 2.0
Hybrid Octree Mesh
ASCII
DATASET UNSTRUCTURED_GRID
POINTS <N> double
<x0> <y0> <z0>
...
CELLS <M> <M*4>
3 <i0> <j0> <k0>
...
CELL_TYPES <M>
5          ← VTK_TRIANGLE
...
POINT_DATA <N>
SCALARS curvature double 1
LOOKUP_TABLE curvature
<r0>
...
```

### `octree.vtk` — leaf octree cells
One hex element per leaf cell.

```
# vtk DataFile Version 2.0
Hybrid Octree Mesh
ASCII
DATASET UNSTRUCTURED_GRID
POINTS <N> double
...
CELLS <M> <M*9>
8 <i0> <i1> <i2> <i3> <i4> <i5> <i6> <i7>
...
CELL_TYPES <M>
12         ← VTK_HEXAHEDRON
...
```

### `dualFullHex.vtk` — full dual hex mesh (before filtering)
Same VTK hex format.  Covers the entire bounding box.

### `dualHex.vtk` — filtered and topologically repaired hex mesh
Only interior hexes.

### `projHex.vtk` — final mesh with surface projection
The final output.  Boundary vertices sit on the input surface.

### `finalMesh.vtk` — same as `projHex.vtk` but written after each quality milestone

---

## RAW hex mesh format (`Mesh::WriteToRaw`)

```
<numPoints> <numElements>
<x0> <y0> <z0> 1
<x1> <y1> <z1> 1
...
<i0> <i1> <i2> <i3> <i4> <i5> <i6> <i7>
...
```
The `1` after each vertex coordinate is a placeholder (unused by the reader).

---

## Reading back intermediate results

`ReadOctree(fileName)`, `ReadDualFullHex(fileName)`, `ReadDualHex(fileName)` parse
the VTK files written by the previous stages, allowing the pipeline to be restarted
from any stage by setting `progress > 0` in `Main.cpp`.

The `progress` variable controls which stages are read from disk vs re-computed:
```cpp
int progress = 0;   // 0: run everything from scratch
                    // 1: skip octree construction (read octree.vtk)
                    // 2: also skip dual mesh extraction (read dualFullHex.vtk)
                    // 3: also skip interior extraction (read dualHex.vtk)
                    // 4: also skip projection (read projHex.vtk)
```
