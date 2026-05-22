# Transition Templates

## Overview

All-hex meshing of an adaptive octree requires specialised element arrangements at
refinement-level boundaries.  The code uses four families of hand-crafted templates.
Each template is defined by a fixed set of vertex positions relative to the octree
cell geometry, and an index table stored in `StaticVars.h` that maps template vertex
indices to hex corner orderings.

A **key invariant**: every hex element in every template has strictly positive
Jacobian in the undeformed (all-octree) configuration.  The subsequent Jacobian
optimisation stage only needs to improve things at the surface.

---

## Octree cell corner numbering

Within a single octree hex cell of size `s` with minimum corner at `(ox, oy, oz)`:

```
Corner 0 = (ox,   oy,   oz  )      Corner 1 = (ox+s, oy,   oz  )
Corner 2 = (ox+s, oy,   oz+s)      Corner 3 = (ox,   oy,   oz+s)
Corner 4 = (ox,   oy+s, oz  )      Corner 5 = (ox+s, oy+s, oz  )
Corner 6 = (ox+s, oy+s, oz+s)      Corner 7 = (ox,   oy+s, oz+s)
```

The dual node (centroid) of each octree cell is placed at
```
(ox + s/2, oy + s/2, oz + s/2)
```

---

## Template A — Regular (1 element per 8-cell star)

When all eight cells meeting at an interior octree vertex have the **same size**,
a single regular hex is formed by connecting the eight centroids:

```
    7 ── 6
   /|   /|
  4 ── 5 |
  | 3 ─|─2
  |/   |/
  0 ── 1
```

Vertex `k` of the hex = centroid of the octree cell that is the `k`-th element in
the 8-cell star (ordered by `idTransform[k]` to match the face convention).

---

## Template B — 13-element template (`t1Id`)

Used at an octree grid vertex where 4 fine cells abut 4 coarse cells across one face
plane.  The coarse cell has side `2s`; the four fine cells have side `s`.

**Local geometry** (32 auxiliary points, `p[0..31]`):

- `p[0..3]`  — centroids of the four fine cells in a 2×2 arrangement (bottom row)
- `p[4..7]`  — same but in the opposite row
- `p[8..15]` — extrapolated points (centred on the coarse cell's level)
- `p[16..31]`— additional interior points placed with empirical offsets to maximise Jacobian

The offset formulae (e.g. `268/375 ≈ 0.715`) were derived by the paper authors to
balance the Jacobian across all 13 elements:
```cpp
p[16] = p[1] + (268/375)*z + 0.072*(p[4]-p[0])
p[21] = p[5] + (1/5)*z - 0.112*(p[1]-p[0]) + 0.056*(p[4]-p[0])
// ...
```
where `z` is the out-of-plane vector pointing from the fine layer toward the coarse
cell centroid.

**Index table** `t1Id[orientation][13][8]`:  two orientations (direction of the coarse
face) × 13 hex elements × 8 corner indices into the `p` array.

---

## Template C — 4-element template (`t2Id`, `t22Id`)

Fills the gap between a 13-element block and an adjacent equal-size transition.

16 points total (8 new + 8 shared with the 13-element block).
4 hexahedral elements.
Two variants:
- `t2Id`  — gap on one side of the 13-template
- `t22Id` — gap on the opposite side

---

## Template D — 3-element template (`t3Id`, `t32Id`, `t33Id`, `t34Id`)

Fills the gap at the "long edge" of the 13-element block.
16 points total.
3 hexahedral elements.
Four variants covering the four possible rotations of the long-edge gap.

---

## Template E — 5-element template (`t4Id`, `t42Id`, `t43Id`, `t44Id`)

Fills a corner gap where a 13-template block meets an adjacent block from an
orthogonal direction.
16 points total.
5 hexahedral elements.
Four variants.

---

## Refinement-once table (`refinementOnce`)

`StaticVars.h::refinementOnce[8][8]` maps the 8 children of a subdivided cell to
their neighbours in the `refinementOnce` adjacency scheme.  It is used when
constructing the sub-template point positions to identify which cells participate.

---

## Template selection logic (pseudocode)

```
for each leaf octree cell i:

    # Regular case
    if all six faces of i have exactly 1 same-size neighbour:
        emit 1-element hex from 8 centroids

    # 13-element case — for each face f:
    if elementValenceNumber[i][f] == 4:
        compute p[0..31]
        emit 13 hexes using t1Id[orient][0..12]

        # Fill gap on perpendicular face pSId[f][0]:
        if elementValenceNumber[i][pSId[f][0]] == 1
           and neighbour's valence on face f is 4:
            compute p16[0..15]
            emit 4 hexes using t2Id[orient][0..3]

        # Fill gap on perpendicular face pSId[f][1]:
        # (same logic, t22Id variant)
        ...

        # Fill gap on pS2Id[f][0] / pS2Id[f][1]:
        # 3-element templates t3Id/t32Id/t33Id/t34Id

        # Corner gaps:
        # 5-element templates t4Id/t42Id/t43Id/t44Id
```

---

## Face orientation conventions

The `stepI` flag in the code encodes which of the two sub-tables of each template
to use.  For the 13-element template:
```cpp
stepI = (face_index == 1 || face_index == 3 || face_index == 5);
```
Face indices 0/2/4 are "bottom/left/front" and 1/3/5 are "top/right/back".
This mirrors the template geometry so that the same index table covers both cases
via the reversal stored in the second row (`t1Id[1][...]`).

---

## `idTransform` table

```cpp
static int idTransform[8] = { 6, 7, 4, 5, 2, 3, 0, 1 };
```
Maps the local ordering of cells in an 8-cell star to the expected ordering of
hex corners (0=xmin,ymin,zmin ... 7=xmax,ymax,zmax).
