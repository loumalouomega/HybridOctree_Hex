# Data Structures

## 1. `Mesh` class (`Mesh.h`)

A flat, C-style container used for every mesh in the pipeline.

```cpp
class Mesh {
public:
    double (*v)[3];   // vertex positions,  v[i][0..2]
    int   **e;        // elements, e[i][j] = vertex index of j-th corner of element i
    int    vNum = 0;  // number of vertices currently stored
    int    eNum = 0;  // number of elements currently stored
    double *r;        // per-vertex scalar field (curvature during init, reused later)

    void Initialize(int numHexa, int numPoint = -1, int pointNumInAnElem = 8);
    void WriteToVtk(const char* fileName, double BOX_LENGTH_RATIO,
                    double START_POINT[3], int elemType = 12, bool writeNormal = false);
    void WriteToRaw(const char* fileName, double BOX_LENGTH_RATIO, double START_POINT[3]);
};
```

The class is used with three different configurations:
- **Triangular surface mesh** (`triMesh`): `pointNumInAnElem = 3`, `r` holds per-vertex curvature.
- **Octree hex mesh** (`octreeMesh`): `pointNumInAnElem = 8`, reused across stages.
- **Working hex mesh** (`hexMesh`): `pointNumInAnElem = 8`, intermediate for dual extraction.

Memory is never freed during the run (no RAII).  The destructor is a no-op.

---

## 2. Octree storage (`hexGen` private members)

### 2a. Complete-tree bit array

```cpp
std::vector<bool> octreeArray;   // size = levelId[octreeDepth + 1]
```

`octreeArray[id] == true` means node `id` has been **subdivided** (is not a leaf).
This is a complete octree laid out level by level.

Index formula for a node at grid position `(x, y, z)` in level `level`:
```
id = levelId[level] + z * levelRes[level]^2 + y * levelRes[level] + x
```

Precomputed tables in `StaticVars.h`:
```
levelRes[l] = 2^l                      // grid cells per axis at level l
levelId[l]  = sum_{k=0}^{l-1} 8^k     // start index of level l in octreeArray
```

So `levelId = {0, 1, 9, 73, 585, 4681, 37449, ...}` and
`levelRes = {1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024}`.

### 2b. Leaf-cell lists

```cpp
std::vector<int> cutArray;    // input to StrongBalancedOctree, also reused
std::vector<int> cutArray1;   // scratch during balancing
std::vector<int> getLevel;    // getLevel[id] = level of node id
int leafNum;                  // number of active leaves
```

`cutArray[0..leafNum-1]` contains the `octreeArray` indices of every leaf cell.
After balancing, leaves that were subdivided are removed and `cutArray` contains
only the final balanced leaf set.

---

## 3. Adaptive refinement information

Triangle lists per refinement level (populated in `GetCellValue`):
```cpp
std::vector<int> refineTri0, refineTri1, refineTri2, refineTri3, refineTri4, refineTri5;
std::vector<int> refineTriPt0, refineTriPt1, refineTriPt2, refineTriPt3, refineTriPt4, refineTriPt5;
```

`refineTri{n}` contains triangle indices that require at least level-`n` refinement.
`refineTriPt{n}` contains the corresponding vertex indices (for curvature-based refinement
each vertex of a high-curvature triangle is pushed; for thickness-based refinement all
three vertices of both triangles are pushed).

---

## 4. Element-face adjacency (`hexGen` private members)

Built once at the start of `DualFullHexMeshExtraction` by `InitiateElementValence`.

```cpp
int (*elementValence)[6][4];      // elementValence[i][f][k] = index of k-th neighbour
                                   // sharing face f of octree element i
int (*elementValenceNumber)[6];   // elementValenceNumber[i][f] = number of neighbours
                                   //   0: boundary
                                   //   1: one equal-size neighbour (regular transition)
                                   //   4: four smaller neighbours (4:1 refinement, 13-template)
```

**Face index convention** (defined in `StaticVars.h::fId`):
```
face 0 = bottom  = corners {0, 1, 2, 3}
face 1 = front   = corners {0, 1, 5, 4}
face 2 = left    = corners {0, 3, 7, 4}
face 3 = right   = corners {1, 2, 6, 5}
face 4 = back    = corners {3, 2, 6, 7}
face 5 = top     = corners {4, 5, 6, 7}
```

Corner numbering for one octree hex:
```
     7 ---- 6
    /|      /|
   4 ---- 5  |
   |  3 --|- 2
   | /    | /
   0 ---- 1
```
where corner 0 = (xmin, ymin, zmin), corner 6 = (xmax, ymax, zmax).

---

## 5. `hexGen` member variables (complete list)

```cpp
int    voxelSize;          // 2^octreeDepth — total grid resolution per axis
int    octreeDepth;        // log2(voxelSize) — maximum refinement depth
int    leafNum;            // current number of leaf octree cells

double BOX_LENGTH;         // world-space bounding-box size (max over x, y, z)
double START_POINT[3];     // world-space lower-left-front corner of bounding box
double BOX_LENGTH_RATIO;   // BOX_LENGTH / voxelSize = size of finest voxel in world coords

std::vector<bool> octreeArray;
std::vector<int>  getLevel, cutArray, cutArray1;

Mesh  triMesh;             // input triangular surface mesh
Mesh  octreeMesh;          // octree hex mesh (reused for filtered + projected mesh)
Mesh  hexMesh;             // intermediate full dual hex mesh

int (*elementValence)[6][4];
int (*elementValenceNumber)[6];

// per-level triangle lists for adaptive refinement
std::vector<int> refineTri0, ..., refineTri5;
std::vector<int> refineTriPt0, ..., refineTriPt5;
```
