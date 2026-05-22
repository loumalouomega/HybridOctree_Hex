# Geometry Utility Functions

## Macros (`Initialization.h`)

```cpp
ORIENT_2D(a, b, c)            // 2D signed area of triangle (a,b,c) — positive if CCW
CROSS(dest, v1, v2)            // 3D cross product
DOT(v1, v2)                    // 3D dot product
SUB(dest, v1, v2)              // dest = v1 - v2
SCALAR(dest, alpha, v)         // dest = alpha * v
```

Used pervasively throughout the geometric predicates.

---

## Triangle-triangle intersection (`Intersect(p1,q1,r1,p2,q2,r2)`)

Implements the Devillers–Guigue algorithm (2002).
Returns 1 if the two triangles intersect, 0 otherwise.

Steps:
1. Compute signed distances of T1's vertices to the plane of T2 (`dp1, dq1, dr1`).
   If all same sign → no intersection.
2. Compute signed distances of T2's vertices to the plane of T1 (`dp2, dq2, dr2`).
   If all same sign → no intersection.
3. Apply `TRI_TRI_3D` macro: permute vertices into a canonical form and call
   `CHECK_MIN_MAX` to test overlap of the intersection intervals on the intersection line.
4. Coplanar case: project to 2D and use `Intersect2D`.

`CHECK_MIN_MAX` tests whether the interval endpoints of the two triangles' intersections
with the common line overlap.

---

## 2D triangle-triangle intersection (`Intersect2D`, `CounterClockwiseIntersection2D`)

Used for the coplanar case.  Projects to the dominant coordinate plane (largest
normal component) and calls the 2D test.

The 2D test uses `INTERSECTION_TEST_VERTEX` and `INTERSECTION_TEST_EDGE` macros that
check six possible configurations of triangle overlap in 2D.

---

## Ray-triangle intersection (`Intersect(a,b,c, p,dir, e, alpha)`)

- Compute the plane equation of triangle `(a,b,c)`: `A*x + B*y + C*z + D = 0`.
- Solve for `alpha` such that `p + alpha*dir` lies on the plane.
- Check barycentric coordinates using the formula:
  ```
  fI = (AP · AC)(AB · AB) - (AP · AB)(AC · AB)
  fJ = (AP · AB)(AC · AC) - (AP · AC)(AB · AC)
  fD = (AC · AC)(AB · AB) - (AC · AB)²
  inside: fI > 0 && fJ > 0 && fI + fJ < fD
  ```
- Returns: `1` inside, `0` outside, `-1` parallel or on edge.

---

## Closest point on triangle (`PointToTri(a,b,c, p, q, currMin)`)

Returns the distance from point `p` to triangle `(a,b,c)` and writes the closest
point to `q`.

1. Project `p` onto the plane of `(a,b,c)` → foot point `q`.
2. Test if `q` is inside the triangle (barycentric test).
3. If inside: return perpendicular distance.
4. If outside: compare distances to all three edges (projected foot) and all
   three vertices; return the minimum.

Early exit: if `|perpendicular distance| >= currMin`, skip the full computation.

---

## Triangle area (`TriArea(a, b, c)`)

Heron's formula applied to side lengths `a, b, c`:
```
s = (a + b + c) / 2
area = sqrt(max(0, s*(s-a)*(s-b)*(s-c)))
```
Used inside `PointToTri` to compute edge-foot distances.

---

## Distance functions

```cpp
double dist(double v[3], double v2[3])         // squared distance between two points
double dist(double x, double y, double z, double v2[3])  // squared distance, one as coords
```

Note: these return **squared** distances.  Comparison with `DIST_THRES = 1e-12`
effectively tests for point coincidence within `1e-6` actual distance.

---

## Dihedral angle computation (inside `ReadRawData`)

For each pair of triangles sharing an edge:
1. Find which edge is shared and the opposite vertices `l1, l2`.
2. Compute `cross1 = l1 × lPublic` and `cross2 = l2 × lPublic`.
3. `cos θ = (cross1 · cross2) / (|cross1| · |cross2|)`.
4. Clamp to `[-1, 1]` and `angle = acos(cos θ)`.
5. Accumulate `r[shared_vertex] += (angle - π)²`.

A flat dihedral (angle = π) contributes 0; a sharp crease (angle → 0 or 2π)
contributes a large value.

---

## Manifold normal sampling (`pointOnSurf`)

`StaticVars.h` contains 146 unit vectors sampled roughly uniformly on the sphere
(arranged in latitude bands of 18 points each at several latitudes, plus poles).
These are used in the manifold check during topology repair.
