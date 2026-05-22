# Dual Full Hexahedral Mesh Extraction

## Entry point: `DualFullHexMeshExtraction(fileName)`

```
DualFullHexMeshExtraction
├── InitiateElementValence()   // build face-adjacency graph for all leaf octree cells
└── template selection loop   // for each octree leaf: pick and instantiate the right template
```

Output: `hexMesh` — a full hex mesh covering the bounding box (no inside/outside filtering yet).

---

## 1. `InitiateElementValence()`

Builds the face-adjacency graph for all `leafNum` octree cells.  Two cells are
"face-adjacent" if they share at least one corner of the face.

```
elementValenceNumber[i][f]:
  0  →  no neighbour on face f (boundary of bounding box)
  1  →  one equal-size neighbour on face f   (regular)
  4  →  four smaller neighbours on face f    (1:4 refinement, coarser cell on left)
```

Note: any other count (e.g. 2, 3) does not appear in a 2:1 balanced octree but the
code handles it defensively.

The face pairing is done with a brute-force O(n²) scan: for each pair `(i,k)` check
whether the "opposite face" of `k` (face `5-f`) has at least 2 points in common with
face `f` of `i`.  If exactly 2 points match → same-size neighbour (`pFlag == 4`).
If exactly 1 point matches → half-size neighbour (`pFlag = matching corner index`).

---

## 2. Dual node placement

Every octree leaf cell `i` has a **dual node** at its centroid:
```
tmp[i][0] = 0.5 * (octreeMesh.v[octreeMesh.e[i][0]][0] + octreeMesh.v[octreeMesh.e[i][6]][0])
tmp[i][1] = 0.5 * (octreeMesh.v[octreeMesh.e[i][0]][1] + octreeMesh.v[octreeMesh.e[i][6]][1])
tmp[i][2] = 0.5 * (octreeMesh.v[octreeMesh.e[i][0]][2] + octreeMesh.v[octreeMesh.e[i][6]][2])
```
(Corner 0 = min corner, corner 6 = max corner.)

---

## 3. Template selection

For each octree leaf `i`, the code checks which transition template applies by
inspecting `elementValenceNumber[i][f]` for `f = 0..5`.

### Case A — Regular (1-element template)

Condition: every neighbour is a single equal-size cell:
```
elementValenceNumber[i][3] == 1
elementValenceNumber[neigh_of_i_in_dir3][2] == 1
elementValenceNumber[i][4] == 1
...
```
(All six face-neighbours have valence 1, and their opposite-face valences are also 1.)

The 8 vertices of the resulting hex are the centroids of 8 mutually adjacent octree cells:
```
p[0] = centroid(i)
p[1] = centroid(i's neighbour in +x direction)
p[2] = centroid(i's neighbour in +x,+y direction)
p[3] = centroid(i's neighbour in +y direction)
p[4] = centroid(i's neighbour in +z direction)
p[5] = centroid(i's neighbour in +x,+z direction)
p[6] = centroid(i's neighbour in +x,+y,+z direction)
p[7] = centroid(i's neighbour in +y,+z direction)
```

### Case B — 13-element template (1:4 refinement transition)

Condition: `elementValenceNumber[i][f] == 4` for some face `f`.

This arises when one face of `i` is shared with four smaller neighbours (one side
is coarser by one level).  The template maps the 4-cell face side to 13 hex elements
that bridge between the coarse and fine sides.

Template geometry uses 32 auxiliary points (`p[0..31]`).  The 13 element index table
is stored in `StaticVars.h::t1Id[2][13][8]` (2 orientations × 13 elements × 8 corners).

The `stepI` flag selects which of the two t1Id sub-tables applies:
```cpp
stepI = (j == 1 || j == 3 || j == 5);  // face index j
```

After instantiating the 13-element template, the code further checks whether
additional 4-element, 3-element, or 5-element transition templates are needed
on adjacent faces of the same octree cell (to fill the gaps around the 13-template).

### Sub-templates of the 13-element block

| Template | #Elements | Condition |
|---|---|---|
| `t2Id`, `t22Id` | 4 | `elementValenceNumber[i][pSId[j][0]] == 1 && neigh_on_that_face has valence 4 in dir j` |
| `t3Id`, `t32Id`, `t33Id`, `t34Id` | 3 | similar adjacency on side faces |
| `t4Id`, `t42Id`, `t43Id`, `t44Id` | 5 | corner-adjacent refinement transitions |

The `pSId[f][0/1]` and `pS2Id[f][0/1]` tables give the face indices adjacent to
face `f` in the two perpendicular directions.

---

## 4. Regular-vertex star detection and vertex reuse

Before applying templates the code builds `collectNum`: the list of octree grid
vertices where 8 leaf cells of different sizes meet.  These are the "irregular"
vertices that must be covered by the 13-template scheme.  The 13-template block
claims such a vertex; entries are removed from `collectNum` to avoid double coverage.

---

## 5. Vertex deduplication

All vertices inserted into `hexMesh` are subject to an O(n²) duplicate check:
```cpp
for (k = 0; k < hexMesh.vNum; k++)
    if (dist(hexMesh.v[k], p[j]) < DIST_THRES) {
        hexMesh.e[hexMesh.eNum][j] = k;   // reuse existing vertex
        break;
    }
```
`DIST_THRES = 1e-12`.

This is the primary performance bottleneck at large scales.  A hash-map or spatial
index would be faster, but was not implemented in the reference code.

---

## 6. Output

`hexMesh.eNum` hexahedral elements written to `dualFullHex.vtk` (VTK type 12,
unstructured grid).
