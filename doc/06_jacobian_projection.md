# Surface Projection and Jacobian Control

## Entry point: `ProjectToIsoSurface(fileName)`

This is the most computationally intensive stage.  Starting from the topologically
correct interior hex mesh, the goal is to:
1. Push the boundary hex vertices onto the input triangular surface.
2. Maintain all scaled Jacobians above the target threshold throughout.

The output is the final mesh written to `projHex.vtk` and also to `finalMesh.vtk`.

---

## Scaled Jacobian (`Sj`)

The **scaled Jacobian** at a corner of a hexahedral element is:
```
SJ = det(J) / (|column_0(J)| * |column_1(J)| * |column_2(J)|)
```
where `J` is the Jacobian matrix of the trilinear mapping from the reference cube to
physical space, evaluated at that corner.

For a hex with corners `p0..p7`:
- At the centre (J evaluated at the centroid of the reference cube):
  ```
  x0 = (p1+p2+p5+p6) - (p0+p3+p4+p7)   (x-axis tangent, scaled by 4)
  x1 = (p2+p3+p6+p7) - (p0+p1+p4+p5)   (y-axis tangent)
  x2 = (p4+p5+p6+p7) - (p0+p1+p2+p3)   (z-axis tangent)
  volume = x0 · (x1 × x2)
  SJ_centre = volume / sqrt(|x0|²·|x1|²·|x2|²)
  ```
- At each of the 8 corners (e.g. corner 0 = (p0,p0,p0) in reference coords):
  ```
  x0 = p1 - p0,   x1 = p3 - p0,   x2 = p4 - p0
  SJ_corner0 = (x0·(x1×x2)) / sqrt(|x0|²·|x1|²·|x2|²)
  ```

`Sj(p0..p7)` returns the minimum over all 9 evaluation points (1 centre + 8 corners).

---

## `iSj` — Jacobian quality classification

`iSj(p0..p7, minIdx[9])` does the same computation as `Sj` but instead of returning
the value, it marks each of the 9 positions:
```
minIdx[k] = -1   if that evaluation point is fine (J > ELEM_THRES)
minIdx[k] =  0   if that evaluation point has inverted Jacobian (J <= 0)
minIdx[k] =  1   if J is positive but below ELEM_THRES (near-zero, warn)
```

---

## Boundary vertex split

Hexes lying on the boundary have faces not shared by any other hex.  Before
optimisation, boundary hex vertices are **split** into two copies:
- **Original position** (index `bP[k]`): the "inner" copy that will be moved by the
  interior smoothing.
- **Projected position** (index `bP[k + sPIdx]`): the copy on the surface that will
  be projected to the nearest triangle.

A new element type is added: for each boundary face, a degenerate hex (face quad
with zero thickness, encoded as a hex with its top and bottom face coincident) is
inserted into `octreeMesh` to represent the coupling between inner and outer vertices.

```
aE[element][corner] = index in the extended vertex list
```
This allows the gradient computation to address every vertex by a flat index
regardless of whether it is inner or on the surface.

---

## Gradient descent optimisation loop

```
while true:
    iteration i++
    Reset gradient g[0..N-1] = 0

    # Jacobian gradient
    for each element j in octreeMesh:
        classify Jacobian at all 9 evaluation points (iSj → minIdx)
        for each bad evaluation point k (minIdx[k] == 0 or 1):
            compute analytical partial derivatives of SJ w.r.t. each of the 8 corners
            accumulate into g[aE[j][corner]]

    # Drag gradient (pull surface vertices toward isosurface)
    for each surface point j = sPIdx .. 2*sPIdx-1:
        compute target = closest point on triMesh to bP[j+sPIdx]
        g[j] += drag_weight * (current_position - target)

    # Update positions
    for j = 0 .. 2*sPIdx-1:
        octreeMesh.v[bP[j]] -= LEARNING_RATE * g[j]
    for j = 2*sPIdx .. 2*sPIdx + |bP2| - 1:
        octreeMesh.v[bP2[j-2*sPIdx]] -= LEARNING_RATE * g[j]

    # Periodic update every UPDATE_EVERY iterations:
    if i % UPDATE_EVERY == 0:
        run SMOOTH_EPOCH passes of Laplacian smoothing
        project surface vertices to nearest triangle
        print progress (badElem count, aveDist, maxDist)
        write intermediate VTK
        if all Jacobians positive AND maxDist < DIST_THRES2:
            tighten ELEM_THRES (0.01 → 0.53, then +0.01 per cycle)
```

---

## Analytical Jacobian gradient

The gradient `∂SJ/∂p_k` is computed analytically for all 9 evaluation-point cases.

For the **centre-point** Jacobian (the most involved formula):
```
SJ_centre = V / (|x0| · |x1| · |x2|)
where V = x0 · (x1 × x2)
```

Taking `∂SJ/∂p0` for the centre case:
```
∂V/∂p0 = (-4)*( x1 × x2 )   [p0 appears with coefficient -1 in all three tangent vectors]
∂|x0|²/∂p0 = -2*x0, etc.
∂SJ/∂p0 = ( ∂V/∂p0 * L - V * ∂L/∂p0 ) / L²
where L = sqrt(|x0|²·|x1|²·|x2|²)
```

For the **corner-point** Jacobians the formulae simplify because each tangent vector
is a single edge of the hex.

The gradients for all 8 corners and all 9 evaluation points are hard-coded in
`ProjectToIsoSurface` (lines ~3000–4100 of `HexGen.cpp`).  Each evaluation point
contributes an additive term to the gradient accumulator `g`.

---

## Laplacian smoothing

Every `UPDATE_EVERY` iterations, one pass of Laplacian smoothing is applied:
```
For each inner boundary vertex j:
    centroid = average position of connected inner neighbours (from cP2[j])
    candidate = random_blend(centroid, current_position)
    if moving to candidate keeps all adjacent Sj > ELEM_THRES:
        accept candidate

For each surface vertex j:
    centroid = average position of connected surface neighbours (from cP[j])
    candidate = random_blend(centroid, current_position)
    project candidate onto nearest triangle → target
    if moving to target keeps all adjacent Sj > ELEM_THRES:
        accept target
```

The random blend factor `prop = rand() / RAND_MAX` prevents oscillation.

---

## Progressive tightening of `ELEM_THRES`

Initially `ELEM_THRES = 0.01` — a very lax threshold used to get all elements
positive quickly.  Once the mesh is fully positive **and** surface vertices are
within `DIST_THRES2 = sqrt(1e-12)` of the surface:
1. First upgrade: `ELEM_THRES = 0.53`.
2. Subsequent upgrades: `ELEM_THRES += 0.01` each cycle.

This progressive tightening ensures the Jacobian improves toward the target quality
without destabilising the optimisation.

---

## `maxDistIdx` — special treatment of worst surface vertex

The surface vertex with the largest distance to the isosurface is tracked as
`maxDistIdx`.  It receives special attention:
- Every 10th smoothing pass, it is forcibly dragged to its nearest-triangle
  projection regardless of Jacobian, to prevent it from being frozen by a local
  minimum.

---

## Connectivity structures

| Structure | Content |
|---|---|
| `bP[0..sPIdx-1]` | indices of inner copies of boundary vertices in `octreeMesh.v` |
| `bP[sPIdx..2*sPIdx-1]` | indices of surface copies (projected targets) |
| `bP2` | non-boundary vertices involved in elements containing boundary vertices |
| `cE[k]` | elements containing the surface copy of boundary vertex `k` |
| `cE2[k]` | elements containing the inner copy of boundary vertex `k` |
| `cP[k]` | surface-copy neighbours of boundary vertex `k` (for smoothing) |
| `cP2[k]` | inner-copy neighbours of boundary vertex `k` |
| `aE[j][c]` | index in the extended flat list corresponding to corner `c` of element `j` |
| `triNum[k]` | index of the closest triangle to boundary vertex `k` |
| `dragCount[k]` | counter for special drag treatment of vertex `k` |
