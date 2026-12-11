# CCD Code Walkthrough

This guide explains `OpenCloth_PBD_SelfCollision_CCD/main.cpp`, the position based dynamics cloth that cannot pass through itself. It follows the code in the order it runs, with line references, so you can read it side by side with the source.

**Line numbers** such as [L858](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L858) are links to that line of `OpenCloth_PBD_SelfCollision_CCD/main.cpp` at commit [`f764c83`](https://github.com/mmmovania/opencloth/tree/f764c83), the version this page describes. Later versions of the file may have moved the code, but the links always open this one.

For the overview and results, see [[PBD Self-Collision with CCD]]. This page is about how the code works.

---

## Contents

1. [The idea in one paragraph](#1-the-idea-in-one-paragraph)
2. [Where CCD sits in a substep](#2-where-ccd-sits-in-a-substep)
3. [The data CCD works on](#3-the-data-ccd-works-on)
4. [One form for every collision: `struct Collision`](#4-one-form-for-every-collision-struct-collision)
5. [Broad phase: finding candidate pairs](#5-broad-phase-finding-candidate-pairs) (including the substep box test)
6. [Narrow phase: the coplanarity cubic](#6-narrow-phase-the-coplanarity-cubic)
7. [Narrow phase: vertex–triangle and edge–edge tests](#7-narrow-phase-vertextriangle-and-edgeedge-tests)
8. [Collision response: `ResolveCollision`](#8-collision-response-resolvecollision)
9. [The driver: `HandleSelfCollisions` and the fail-safe](#9-the-driver-handleselfcollisions-and-the-fail-safe)
10. [A worked example](#10-a-worked-example)
11. [Why the cloth never ends up intersecting](#11-why-the-cloth-never-ends-up-intersecting)
12. [Dragging and the speed limit](#12-dragging-and-the-speed-limit)
13. [The debug view and the statistics](#13-the-debug-view-and-the-statistics)
14. [Parameters you can tune](#14-parameters-you-can-tune)
15. [Limitations, and things noticed while writing this](#15-limitations-and-things-noticed-while-writing-this)
16. [Suggested reading order and references](#16-suggested-reading-order-and-references)

---

## 1. The idea in one paragraph

In each substep, PBD moves every particle from a start position `X[i]` to an end position `tmp_X[i]`. Self-collision with only particles (the other demo) checks the end positions, so a thin cloth can jump through itself between two checks. **Continuous collision detection (CCD)** instead treats the motion as a straight line, `x(t) = X + t·(tmp_X − X)` for `t ∈ [0,1]`, and asks: *at any moment during this motion, does a vertex pass through a triangle, or an edge through another edge?* Those are the only two ways two triangle meshes can pass through each other. When it finds such an event, it moves the end positions so that the pair stays on the side it started on, at least `thickness` apart. Whatever still crosses after a few passes is put back at its start position, which is known to be collision free. This follows Bridson, Fedkiw and Anderson, *Robust Treatment of Collisions, Contact and Friction for Cloth Animation* (SIGGRAPH 2002), which builds on Provot (1997).

The file's own summary is in the header comment, [L26–47](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L26-L47).

---

## 2. Where CCD sits in a substep

`StepPhysics` ([L1138–1154](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1138-L1154)) runs `SUBSTEPS = 4` substeps per 1/60 s frame ([L90](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L90)):

```
StepPhysics(dt)                                   L1138
  candidates_valid = false        // new candidate pairs once per frame   L1140
  for each substep (h = dt/4):
    ComputeForces()               // gravity                              L373
    IntegrateExplicitWithDamping(h)                                        L381
        V += g·h, damping, speed limit, tmp_X = X + V·h, dragged particle
    UpdateInternalConstraints(h)  // 10 PBD iterations: distance, bending, ground   L522
    EllipsoidCollision()          // push out of the ellipsoid (discrete)  L508
    HandleSelfCollisions(...)     // <-- CCD: fixes tmp_X                  L1081
    Integrate(h)                  // V = (tmp_X - X)/h,  X = tmp_X          L451
```

Two things to notice:

* **CCD runs last, after every other position correction.** So it checks the *final* motion of the substep. Anything that moved particles earlier (constraints, ground, ellipsoid) is included in the straight-line motion `X → tmp_X` that it tests.
* **There is no separate velocity response.** `Integrate` ([L451–457](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L451-L457)) derives the velocity from the corrected positions, `V = (tmp_X − X)/h`. When CCD pushes a particle back, its velocity changes accordingly, as usual in PBD. A frozen particle (`tmp_X = X`) gets zero velocity.

---

## 3. The data CCD works on

| Variable | Line | Meaning |
|---|---|---|
| `X` | [L137](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L137) | position at the **start** of the substep. Always collision free. |
| `tmp_X` | [L138](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L138) | position at the **end** of the substep: predicted, then corrected by constraints and by CCD |
| `W` | [L141](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L141) | inverse mass. 0 = pinned or dragged; such a particle is never moved by the response |
| `indices` | [L145](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L145) | three particle indices per triangle |
| `edges` | [L146](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L146) | two particle indices per **unique** edge |
| `thickness` | [L150](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L150) | 0.02 m: the distance CCD keeps between surfaces |
| `spacing` | [L87](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L87), set at [L256](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L256) | grid spacing: 4/30 = 0.133 m (hanging cloth), 6/80 = 0.075 m (ribbon) |
| `CCD_ITERATIONS` | [L151](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L151) | 5 resolve passes before the fail-safe |
| `num_contacts`, `num_frozen` | [L152–153](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L152-L153) | statistics shown in the window title ([L1450–1452](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1450-L1452)) |
| `sub_lo`, `sub_hi` | [L576–580](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L576-L580) | each particle's box for the current substep (section 5.6) |
| `debug_view`, `num_rebuilds`, `num_tested`, `broad_ms`, `narrow_ms` | [L582–588](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L582-L588) | the debug view and the timing statistics (section 13) |

**Triangles and edges** are built in `InitScene` ([L329–355](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L329-L355)). Each quad is split into two triangles along alternating diagonals ([L339–347](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L339-L347)), which avoids a directional bias in the folds. For the edges, each quad contributes its top edge, its left edge and its diagonal; the right and bottom borders are added only for the last column and row ([L348–353](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L348-L353)). So every edge appears exactly once:

* hanging cloth: 31×31 = 961 particles, 1,800 triangles, 3·900 + 30 + 30 = 2,760 edges (30·31 horizontal + 31·30 vertical + 900 diagonals)
* ribbon: 5×81 = 405 particles, 640 triangles, 1,044 edges

Unique edges matter: duplicate edges would test every edge–edge pair twice.

---

## 4. One form for every collision: `struct Collision`

[L535–554](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L535-L554). This is the key design choice that keeps the response code short.

```cpp
struct Collision {
    int i[4];       // four particles
    double w[4];    // weights
    dvec3 n;        // contact normal, pointing to the side the pair started on
};
```

Both kinds of collision involve exactly four particles, and in both cases the **separation** along the normal is a weighted sum of their positions:

```
separation = dot(n, w0·x[i0] + w1·x[i1] + w2·x[i2] + w3·x[i3])
```

* **Vertex p – triangle (a, b, c)**, closest point on the triangle `u·a + v·b + s·c` (barycentric, u+v+s = 1):
  `i = {p, a, b, c}`, `w = {1, −u, −v, −s}` → separation = `dot(n, p − closest point)`.
* **Edge (p1,p2) – edge (q1,q2)**, closest points at parameters `a` on the first edge and `b` on the second:
  `i = {p1, p2, q1, q2}`, `w = {−(1−a), −a, 1−b, b}` → separation = `dot(n, Q − P)`.

The weights of each collision sum to zero. That means moving all four particles by the same vector does not change the separation, which is what you want: translation is not a collision.

`n` is oriented so that the separation was **positive at the start** of the substep (`OrientCollision`, [L845](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L845)). So for every collision the goal is simply: *make the separation at the end at least `thickness`*. `ResolveCollision` (section 8) never needs to know which kind of collision it is handling.

All CCD arithmetic is in **double precision** (`typedef glm::dvec3 dvec3`, [L548](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L548); the helper `D()` at [L596](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L596) converts). The cubic in section 6 is a difference of products of nearly equal numbers, and in float it produced false collisions on nearly flat cloth lying on the ground.

---

## 5. Broad phase: finding candidate pairs

Testing every vertex against every triangle would be 961 × 1,800 ≈ 1.7 million tests per pass. The broad phase reduces that to the pairs that could possibly touch.

### 5.1 One box per particle ([L676–681](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L676-L681))

```cpp
float reach = min(1.5f * glm::length(V[i]) * time, 3.0f * spacing) + margin;
part_lo[i] = glm::min(X[i], tmp_X[i]) - glm::vec3(reach);
part_hi[i] = glm::max(X[i], tmp_X[i]) + glm::vec3(reach);
```

Each particle's box covers its start and its predicted end, plus a `reach`:

* `time` is the time left until the end of the frame (`h · (SUBSTEPS − s)`, passed in at [L1149](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1149)). The box is meant to hold the particle for **all remaining substeps of the frame**, so the candidates can be reused (5.4). `1.5 × speed × time` allows for some acceleration, capped at 3 grid spacings.
* `margin = thickness + 0.25·spacing` ([L673](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L673)): proximity tests reach `thickness` beyond the surface, and the collision response itself moves particles a little.

### 5.2 Boxes of triangles and edges ([L683–690](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L683-L690))

A triangle's box is the union of its three particles' boxes (`UnionBox`, [L604](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L604)), an edge's the union of its two. Because they are built from the *swept* particle boxes, they cover the whole motion, not just one moment.

### 5.3 The spatial hash ([L556–653](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L556-L653))

`BuildHash` ([L624](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L624)) puts every triangle box (and separately every edge box) into all grid cells it overlaps. The cell size is `2·spacing` ([L672](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L672)). Cells are mapped to a table of `2·count + 1` entries by `HashCell` ([L598](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L598)), the usual multiply-and-XOR hash with large primes (Teschner et al. 2003).

The table is built with a **counting sort**, in three passes:

1. count the entries per table slot ([L629–636](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L629-L636)),
2. running sum, so `cell_start[h]` becomes the *end* of slot h ([L638–643](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L638-L643)),
3. fill in, decrementing `cell_start[h]` for each entry ([L645–652](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L645-L652)). Afterwards `cell_start[h]` is the *start* of slot h, and slot h holds `cell_items[cell_start[h] .. cell_start[h+1]−1]`.

This uses two flat arrays and no per-cell lists or allocations, which is why it is fast. Two different cells can share a table slot (hash collisions); that only costs a few extra box tests, never a missed pair.

### 5.4 Collecting the pairs ([L700–736](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L700-L736))

* **Vertex–triangle** ([L701–717](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L701-L717)): for every particle, look up the cells its box overlaps, and for each triangle found:
  * `tri_stamp[t] == id` → this triangle was already seen for this particle (it can be in several cells), skip ([L709–710](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L709-L710));
  * the boxes must really overlap ([L711](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L711)), since sharing a hash slot is not enough;
  * skip triangles the vertex belongs to ([L712](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L712)).
* **Edge–edge** ([L720–736](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L720-L736)): the same with edges, keeping only `f > e` so every pair is reported once ([L727](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L727)), and skipping edges that share a vertex ([L731](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L731)), since those always "touch".

Note that triangles *next to* the vertex (sharing an edge with a triangle that contains it) are still tested. That is correct: a vertex can be pushed through a neighbouring triangle when the cloth folds sharply.

### 5.5 Candidates once per frame ([L568–572](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L568-L572), [L656–663](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L656-L663), [L1091](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1091))

`StepPhysics` sets `candidates_valid = false` once per frame ([L1140](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1140)). The first `HandleSelfCollisions` call of the frame builds the candidates; later substeps reuse them as long as **every particle stays inside its box**, start and end (`InsideBoxes`, [L656](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L656)). If any particle leaves its box, the candidates are rebuilt ([L1091–1094](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1091-L1094) and [L1113–1116](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1113-L1116)). This makes the broad phase cost about once per frame instead of once per substep, and the check keeps it safe.

---

### 5.6 The substep box test ([L576–580](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L576-L580), [L981–1001](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L981-L1001), [L1021–1022](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1021-L1022), [L1032–1033](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1032-L1033))

The candidates from 5.4 are found with boxes that cover each particle's motion for the **whole frame**. While the cloth moves fast those boxes are large: 40,000–130,000 candidates. But within any one substep, most of those pairs are far apart. Before this test was added, every substep still ran the full narrow phase (the cubic, section 6) on all of them, which was most of the demo's time, even with nothing near a collision.

So `DetectCollisions` now first computes a tight box per particle **for the current substep only** (`UpdateSubstepBoxes`, [L981–990](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L981-L990)):

```cpp
sub_lo[i] = glm::min(X[i], tmp_X[i]) - pad;     // pad = thickness
sub_hi[i] = glm::max(X[i], tmp_X[i]) + pad;
```

and skips a candidate pair if the union of its particles' substep boxes do not overlap (`SubstepBoxesOverlap`, [L992–1001](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L992-L1001); called at [L1021–1022](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1021-L1022) for vertex–triangle and [L1032–1033](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1032-L1033) for edge–edge).

**Why this is safe.** Every narrow-phase test needs the two primitives to come within `thickness` of each other at some time in the substep:

* the proximity test (7.1) needs them closer than `thickness` at the end;
* a crossing (7.2) needs them to touch;
* the side-flip backup (7.3) needs the vertex within `thickness` of the triangle at the start or the end.

A point of the motion is always inside its particle's substep box, and every box is enlarged by `thickness`. So if two primitives come within `thickness` of each other, their padded boxes overlap. If the boxes are apart, none of the tests can report a collision, and skipping the pair changes nothing.

The boxes are recomputed at the start of every `DetectCollisions` call, so after a resolve pass has moved `tmp_X` they are current again.

**Effect.** About 85% of the candidates are skipped on average, and the demo runs 1.8–2.8× faster (hanging cloth released onto the ellipsoid 15.6 → 8.9 ms per frame, ribbon 16.2 → 7.9 ms, a corner dragged through the cloth 39.9 → 14.2 ms). An independent triangle–triangle intersection check found no intersections in any of these runs. Rebuilding the candidates every substep with tight boxes instead was also tried, and was slower: the rebuild costs more than it saves.

---

## 6. Narrow phase: the coplanarity cubic

### 6.1 Why coplanarity ([L535–539](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L535-L539))

A vertex can only pass through a triangle at a moment when the vertex and the triangle's three corners lie in one plane. The same holds for two edges: they can only cross when their four end points are coplanar. So the first question is *when are the four points coplanar?*

Four points a, b, c, d are coplanar exactly when the volume they span is zero:

```
f = dot( cross(b−a, c−a), d−a ) = 0
```

### 6.2 It is a cubic in t (`CoplanarityCubic`, [L794–804](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L794-L804))

With linear motion every point is `x(t) = x0 + t·v`, where `v = tmp_X − X`. Working relative to `a`:

```
B(t) = B0 + t·Bv     (B0 = b0−a0, Bv = vb−va)
C(t) = C0 + t·Cv
D(t) = D0 + t·Dv
```

The cross product of two linear functions is quadratic:

```
cross(B(t), C(t)) = X0 + t·X1 + t²·X2
   X0 = cross(B0, C0)
   X1 = cross(B0, Cv) + cross(Bv, C0)
   X2 = cross(Bv, Cv)
```

and the dot product with `D(t)` makes it cubic:

```
f(t) = coef[0] + coef[1]·t + coef[2]·t² + coef[3]·t³
coef[0] = X0·D0
coef[1] = X1·D0 + X0·Dv
coef[2] = X2·D0 + X1·Dv
coef[3] = X2·Dv
```

That is exactly [L796–803](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L796-L803). For vertex–triangle the call is `CoplanarityCubic(a, b, c, p)` ([L880](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L880)). For edge–edge it is `(p1, p2, q1, q2)` ([L942](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L942)).

### 6.3 Finding the roots in [0,1] (`CubicRoots`, [L742–791](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L742-L791))

Only roots between 0 and 1 matter (during this substep). The function works in four stages:

1. **Normalise** ([L743–748](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L743-L748)): divide by the largest coefficient, so the tolerances below do not depend on the scale of the scene. If all coefficients are ~0, the four points stay coplanar during the whole motion (for example a vertex sliding inside the plane of a flat triangle). Then there is no single crossing time, so it returns t = 0, 0.5 and 1 and lets the distance test decide ([L744–747](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L744-L747)).

2. **Quick rejection with Bernstein coefficients** ([L750–755](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L750-L755)). On [0,1] a cubic can be rewritten in the Bernstein basis, and its graph lies inside the convex hull of its four Bernstein coefficients:

   ```
   b0 = c0
   b1 = c0 + c1/3
   b2 = c0 + (2·c1 + c2)/3
   b3 = c0 + c1 + c2 + c3
   ```

   If all four have the same sign, the cubic cannot be zero on [0,1]. This is cheap and rejects most candidate pairs before any root finding (the same idea is the basis of Tang et al. 2014).

3. **Split at the extrema** ([L757–774](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L757-L774)). The derivative `3c3·t² + 2c2·t + c1` has at most two roots. Splitting [0,1] at those that lie inside gives up to three intervals on which the cubic is **monotonic**, so each contains at most one root.

4. **Bisection** ([L776–789](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L776-L789)). On each interval where the sign changes, 50 halvings narrow the root to about 1e-15. Bisection is slower than Newton's method, but it cannot jump out of the interval or diverge, which matters more here. A value of exactly zero at an interval start is reported as a root directly ([L781](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L781)).

The roots are returned in increasing order, so the **first** contact in time is tested first.

---

## 7. Narrow phase: vertex–triangle and edge–edge tests

`TestVertexTriangle` ([L858–917](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L858-L917)) and `TestEdgeEdge` ([L920–979](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L920-L979)) have the same three-part structure. Each returns `true` and fills in a `Collision` when the pair collides.

### 7.1 Part 1: proximity at the end ([L864–877](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L864-L877), [L926–939](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L926-L939))

*Only when `proximity` is true* (the resolve passes; the fail-safe turns it off, see section 9).

First a cheap box check: is the end position of the vertex within `thickness` of the triangle's end box ([L865–868](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L865-L868))? If so, compute the true closest point on the triangle at the end (`ClosestOnTriangle`, [L808](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L808)) and check the distance ([L872](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L872)). Closer than `thickness` → collision, with the normal along `p − closest point` ([L874](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L874)).

This keeps surfaces apart even when they do not cross. Without it, cloth resting on cloth would sit at zero distance, and the next tiny motion would have to be caught by the cubic in its most ill-conditioned case.

### 7.2 Part 2: crossing during the motion ([L879–892](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L879-L892), [L941–955](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L941-L955))

Compute the cubic and its roots. For each root `t` (earliest first), move all four points to time `t` ([L884](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L884)), find the closest point there, and check whether the vertex actually **touches** the triangle:

```cpp
if(glm::length(pt - q) < 1e-6 + 1e-3*thickness)     // L887
```

The coplanarity root only says the four points are in one plane; the vertex may be in that plane but outside the triangle. The distance test filters those out. The tolerance (about 2e-5 m) covers the rounding of the root.

On a hit, the normal is the triangle normal at time t ([L889](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L889)), since at contact `p − q` is zero and has no direction. `OrientCollision` then flips it to the starting side.

Edge–edge is the same with `ClosestOnSegments` ([L830](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L830)), which returns the parameters `s, t` of the closest points on two segments (Ericson, *Real-Time Collision Detection*, 5.1.9). The normal at contact is `cross(edge1, edge2)`.

### 7.3 Part 3: the side-flip backup ([L894–915](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L894-L915), [L957–977](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L957-L977))

This handles the one case where the cubic cannot be trusted: **tiny motion while the four points are nearly coplanar**. Typically this is cloth lying flat on cloth. All coefficients are then tiny differences of rounded numbers, and the roots can be wrong.

The backup compares which side of the triangle the vertex is on at the start and at the end:

```cpp
s0 = dot(n0/|n0|, p0 − a0);   s1 = dot(n1/|n1|, p1 − a1);    // signed distances, L901
if(s0*s1 <= 0 && |s0| < thickness && |s1| < thickness)        // side changed, and close   L902
```

A side change alone is not a crossing: the vertex may have gone around the triangle's edge. So it also requires that the vertex was **over** the triangle at the start or the end. "Over" means its closest point on the triangle is straight below it: the distance to the closest point equals the plane distance ([L906–907](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L906-L907)). For edges, "over" means the closest points lie strictly inside both segments ([L968–969](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L968-L969)).

### 7.4 Closest-point helpers

* `ClosestOnTriangle` ([L808–827](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L808-L827)) is Ericson's region test. It checks the three vertex regions, three edge regions and the face, and returns **barycentric weights** rather than a point, because the weights are exactly what `Collision::w` needs.
* `ClosestOnSegments` ([L830–842](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L830-L842)) handles degenerate segments and parallel edges (`denom ≈ 0`, [L838](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L838)), then clamps both parameters to [0,1].

### 7.5 Orienting the normal (`OrientCollision`, [L845–855](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L845-L855))

1. Use the contact direction if it has a length, otherwise the fallback (triangle normal or edge cross product).
2. Compute the separation at the **start** of the substep with the same weights ([L851–852](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L851-L852)).
3. If it is negative, flip `n` ([L853](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L853)).

After this, a positive separation always means "on the side where the pair started". This is how the code knows which way to push without storing any inside/outside information. It is also why the method needs a collision-free start: on an already tangled cloth, the start side is the wrong side.

---

## 8. Collision response: `ResolveCollision`

[L1044–1077](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1044-L1077). The goal is to move the four end positions so that the separation becomes `1.01 × thickness`. The 1% extra keeps the pair from being reported again just because of rounding ([L1054–1056](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1054-L1056)).

This is a PBD constraint projection. The constraint is `C(x) = Σ w_k · dot(n, x_k) − target`, and its gradient with respect to particle k is `w_k · n`. The standard PBD step moves each particle along its gradient, scaled by its inverse mass:

```
Δx_k = s · w_k · invm_k · n
s = (target − separation) / Σ_k (w_k² · invm_k)
```

That is [L1048–1061](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1048-L1061):

```cpp
sep   += c.w[k] * dot(c.n, tmp_X[c.i[k]]);   // current separation
denom += c.w[k]*c.w[k] * invm[k];
double delta = 1.01*thickness - sep;
double s = delta / denom;
double f = s * c.w[k] * invm[k];             // how far particle k moves along n
```

Properties of this rule:

* **Momentum is conserved** when no particle is pinned, because `Σ m_k·Δx_k = s·n·Σ w_k = 0` (the weights sum to zero, section 4).
* **Heavier particles move less**, and pinned or dragged particles (`W = 0`) do not move at all. The others make up for them.
* **The closest point decides who moves.** A vertex hitting a triangle near corner `a` mostly pushes `a`, through the barycentric weight.

Three safeguards follow:

* **Correction cap** ([L1063–1067](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1063-L1067)): no particle moves more than `0.5·spacing` in one pass. When the other particles cannot move (pinned), the formula can ask a particle with a small weight to move very far; that kick looked like an explosion. The rest is left to the next pass, or to the fail-safe.
* **Never into the ground** ([L1070–1073](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1070-L1073)): if the correction would push a particle below y = 0, its vertical part is clipped. Otherwise the ground collision of the next substep would push the particle straight up again, possibly through the layer lying on top of it.
* **`moved` flags** ([L1075](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1075)): every particle this pass touched is marked, so the next pass only retests pairs that involve a moved particle (section 9).

Collisions are resolved **one after another** (Gauss–Seidel), each seeing the corrections of the earlier ones.

---

## 9. The driver: `HandleSelfCollisions` and the fail-safe

[L1079–1136](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1079-L1136). Called once per substep, after all other corrections.

### 9.1 Resolve passes ([L1086–1103](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1086-L1103))

```
moved = all 0
for pass = 0 .. CCD_ITERATIONS-1:
    rebuild candidates if needed (first time this frame, or a particle left its box)
    DetectCollisions(proximity = true, only_moved = pass > 0 && not rebuilt)
    if no collisions: return              // clean: done
    moved = all 0
    ResolveCollision on every collision   // marks moved particles
```

`DetectCollisions` ([L1003–1042](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1003-L1042)) runs the narrow phase over the candidates. Each candidate goes through two cheap checks first:

1. With `only_moved`, it skips any pair none of whose four particles moved in the last pass ([L1019–1020](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1019-L1020), [L1030–1031](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1030-L1031)). Those pairs had no collision before, and nothing about them changed. In practice the passes after the first only test a small fraction of the candidates.
2. The substep box test (section 5.6, [L1021–1022](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1021-L1022), [L1032–1033](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1032-L1033)).

Only pairs that pass both reach `TestVertexTriangle` / `TestEdgeEdge`. The function also counts the tested pairs for the window title ([L1039–1040](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1039-L1040)), records which pairs were tested for the debug view ([L1009–1013](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1009-L1013)), and adds its time to `narrow_ms` ([L1041](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1041)).

### 9.2 The fail-safe ([L1105–1135](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1105-L1135))

If collisions are still left after 5 passes (for example a corner dragged hard into a fold), the code stops trying to be clever:

```
frozen = all 0
loop:
    DetectCollisions(proximity = false, ...)     // real crossings only
    for every particle of every crossing collision, not yet frozen:
        tmp_X = X        // back to the start position
        frozen = 1
    if nothing new was frozen: stop
```

* **Why `proximity = false`:** the fail-safe only has to prevent crossings. Freezing pairs that are merely closer than `thickness` would freeze large flat areas of resting cloth for no reason.
* **Why it loops:** freezing a particle changes its motion (to none), which can create a new crossing with a neighbour that is still moving. So it repeats until a pass freezes nothing new.
* **Why it ends:** every round freezes at least one more particle, and there are only `total_points` of them. In the worst case everything involved is back at the start position, and the start is collision free.

Frozen particles get zero velocity in `Integrate` (`tmp_X = X`). That is the "stuck for a moment" effect mentioned in the header comment ([L45–47](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L45-L47)). The window title shows how many particles were frozen in the last substep.

---

## 10. A worked example

A vertex falls straight through a flat triangle. Hanging-cloth values: thickness 0.02 m, spacing 0.133 m, all four particles with the same inverse mass `W`.

* Triangle, not moving: `a = (0,0,0)`, `b = (1,0,0)`, `c = (0,0,1)`
* Vertex: from `p0 = (0.2, 0.05, 0.2)` to `p1 = (0.2, −0.05, 0.2)`

**Proximity (7.1).** At the end the vertex is 0.05 below the triangle's plane, outside its box ± 0.02. No proximity hit, so the code goes on to the cubic.

**Cubic (6.2).** `cross(b−a, c−a) = cross((1,0,0), (0,0,1)) = (0,−1,0)`, and `p(t) − a = (0.2, 0.05 − 0.1t, 0.2)`, so

```
f(t) = −(0.05 − 0.1t) = −0.05 + 0.1t      coef = {−0.05, 0.1, 0, 0}
```

Bernstein coefficients after normalising (divide by 0.1): −0.5, −0.17, 0.17, 0.5. The signs differ, so the pair is not rejected. The only root is `t = 0.5`.

**Touch test (7.2).** At t = 0.5 the vertex is at `(0.2, 0, 0.2)`. Its closest point on the triangle is itself, with barycentric weights `(0.6, 0.2, 0.2)`, and the distance is 0 < 2e-5. Collision.

* `w = {1, −0.6, −0.2, −0.2}`
* Normal: triangle normal `(0,−1,0)`. At the start, the separation is `p0 − (0.6a + 0.2b + 0.2c) = (0, 0.05, 0)`, and `dot((0,−1,0), (0,0.05,0)) = −0.05 < 0`, so the normal flips to `n = (0,1,0)`. Up is the side the vertex came from.

**Response (8).**

```
separation at the end = dot(n, p1 − (0.6a1 + 0.2b1 + 0.2c1)) = −0.05
delta  = 1.01·0.02 − (−0.05) = 0.0702
denom  = (1² + 0.6² + 0.2² + 0.2²)·W = 1.44·W
s      = 0.0702 / (1.44·W)
moves  = s·w_k·W:  vertex +0.04875,  a −0.02925,  b −0.00975,  c −0.00975   (along y)
```

All are below the cap of `0.5·spacing = 0.067`. After the response the vertex is at y = −0.00125, and the triangle's closest point at `0.6·(−0.02925) + 0.4·(−0.00975) = −0.02145`. The separation is `−0.00125 + 0.02145 = 0.0202 = 1.01·thickness` ✓. The vertex is back above the triangle, the triangle was pushed down a little, and the total momentum along y is `m·(0.04875 − 0.02925 − 2·0.00975) = 0`.

If the vertex had moved faster, say from y = +0.1 to −0.1, the vertex's share would be 0.084, above the cap. It would be clipped to 0.067, and the next pass would finish the job.

---

## 11. Why the cloth never ends up intersecting

The guarantee is an **invariant**: *`X` is always intersection free.*

1. At the start, the scene is built without intersections (`InitScene`).
2. In each substep, `HandleSelfCollisions` returns in one of two ways:
   * from the resolve loop, when a full detection pass, with proximity, finds nothing ([L1098–1099](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1098-L1099)), or
   * from the fail-safe, when a crossing-only detection finds nothing new to freeze ([L1133–1134](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1133-L1134)).

   Either way, the straight-line motion `X → tmp_X` crosses nothing among the candidate pairs.
3. The candidates contain every pair that can touch, because every particle is inside its box (checked by `InsideBoxes`, rebuilt otherwise).
4. `Integrate` sets `X = tmp_X`, so the invariant holds for the next substep.

What this relies on:

* **The start must really be clean.** If the cloth is ever tangled (for example after pressing **c** to turn self-collision off, letting it pass through itself, and turning it back on), CCD will faithfully keep it tangled, because "the side it started on" is the wrong side. Press space to reset.
* **Tolerances.** Roots are found to about 1e-15 in `t`, and a touch needs a distance under ~2e-5 m. The proximity layer (`thickness = 0.02`) makes sure surfaces rarely get anywhere near that close, so the delicate tests seldom have to decide anything. The side-flip backup covers the remaining nearly coplanar cases.
* **Floats in storage.** Positions are stored as `float` and only computed in `double`. The `1.01·thickness` target leaves room for the rounding when the result is stored.

---

## 12. Dragging and the speed limit

Two things in `IntegrateExplicitWithDamping` exist only to keep CCD cheap and robust.

**Speed limit** ([L421–428](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L421-L428)): no particle moves more than one grid spacing per substep (`spacing/h`, 32 m/s for the hanging cloth). Long motions make big swept boxes, so more candidates, and the cubic becomes less well conditioned. One spacing per substep is far faster than any normal cloth motion, so you only notice it with violent dragging.

**Dragging** ([L438–448](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L438-L448), mouse handling [L1163–1243](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1163-L1243)):

* On mouse down, the picked particle's inverse mass is set to 0 ([L1183–1184](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1183-L1184)), so constraints and collision responses never move it. Its neighbours give way instead.
* The mouse sets `drag_target` ([L1237](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1237)), and the particle moves towards it by **at most half a spacing per substep** ([L444](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L444)), *by setting `tmp_X`*. It goes through the same CCD as everything else, so dragging a corner into the cloth is stopped at the cloth (the dragged particle cannot move, so the particles it would cross are pushed away, or frozen).
* On release, its inverse mass is restored ([L1205](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1205)).

---

## 13. The debug view and the statistics

**D** ([L1266–1269](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1266-L1269)) cycles `debug_view` through four states (names at [L584](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L584)). `DrawBroadPhaseDebug` ([L1306–1362](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1306-L1362)) draws the view with the depth test off, so the structure shows through the cloth. It is called from `OnRender` at [L1519](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1519), after the cloth.

| View | What it draws | Code |
|---|---|---|
| off | nothing | |
| hash grid cells | every grid cell of the triangle hash that holds at least one triangle box, coloured blue (one triangle) to red (the most crowded cell). It recomputes the cells from `tri_lo`/`tri_hi` with `CellRange`, counting triangles per cell in an `unordered_map`. The hash itself maps these cells to a table of 2·triangles+1 slots; the view shows the cells, not the slots. | from [L1319](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1319) |
| particle boxes | each particle's box for the frame, `part_lo`/`part_hi` (yellow). These are the boxes of 5.1: watch them grow when the cloth moves fast. | from [L1339](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1339) |
| candidate pairs | one line per candidate: vertex to triangle centre, and edge centre to edge centre. Bright (orange for vertex–triangle, magenta for edge–edge): passed the substep box test and went to the narrow phase. Dark: skipped by it. | from [L1343](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1343) |

`BoxLines` ([L1296–1304](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1296-L1304)) emits the twelve edges of a box inside a `glBegin(GL_LINES)` block.

The **window title** ([L1450–1452](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1450-L1452)) shows, per frame:

* `contacts`, `frozen`: collisions found in the first pass, and particles frozen by the fail-safe, in the last substep;
* `broad: n rebuild(s) x ms`: how often `FindCandidates` ran this frame and how long it took (`num_rebuilds++` at [L671](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L671), time added at [L738](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L738));
* `candidates`, `tested`: the candidate pairs, and how many passed the box tests in the first pass of the last substep;
* `narrow: x ms`: time in `DetectCollisions` this frame.

The counters are reset at the start of each frame in `StepPhysics` ([L1141–1142](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1141-L1142)). `NowMs` ([L590–594](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L590-L594)) reads `QueryPerformanceCounter` in milliseconds.

**Reading the numbers.** While the hanging cloth hangs still, about 6,000 pairs are tested every substep even though nothing can collide. They are triangles one or two grid spacings apart in the flat cloth, so close that no box test can skip them. Skipping those needs self-collision culling with normal cones (section 15).

---

## 14. Parameters you can tune

| Parameter | Where | Value | Effect of increasing it |
|---|---|---|---|
| `thickness` | [L150](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L150) | 0.02 m | Surfaces rest further apart. More robust, but folds look thicker and more pairs are in proximity. |
| `CCD_ITERATIONS` | [L151](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L151) | 5 | Fewer frozen particles in hard cases, more time per substep. |
| `SUBSTEPS` | [L90](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L90) | 4 | Shorter motions per substep: easier collisions, more cost. |
| speed limit | [L423](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L423) | `spacing/h` | Allows faster motion, larger boxes, more candidates. |
| drag speed | [L444](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L444) | `0.5·spacing` per substep | Snappier dragging, more fail-safe freezing in hard drags. |
| correction cap | [L1066](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1066) | `0.5·spacing` | Fewer passes needed, but risk of visible kicks. |
| hash cell size | [L672](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L672) | `2·spacing` | Fewer cells per box, but more primitives per cell. |
| box margin | [L673](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L673) | `thickness + 0.25·spacing` | Candidates stay valid longer, but there are more of them. |
| touch tolerance | [L887](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L887), [L950](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L950) | `1e-6 + 1e-3·thickness` | Catches more borderline touches; too large reports false collisions. |
| substep box padding | [L985](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L985) | `thickness` | Must be at least the thickness to stay safe (5.6); larger only tests more pairs. |

---

## 15. Limitations, and things noticed while writing this

**Known limitations** (also on [[PBD Self-Collision with CCD]]):

* **No friction in self-contact.** The response only acts along the normal, so cloth slides freely on cloth.
* **The fail-safe freezes instead of solving.** Rigid impact zones (Provot 1997; Bridson et al. 2002) would move a cluster of colliding particles together as one rigid body, keeping its momentum instead of stopping it. That is on the Roadmap (0.5).
* **The ellipsoid is not part of CCD.** `EllipsoidCollision` ([L508](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L508)) only pushes end positions out of the ellipsoid. A particle moving fast enough could pass through the ellipsoid within one substep; the speed limit makes that unlikely at this size.
* **Single-threaded.** The narrow phase over the candidates is independent per pair and would parallelise well (detection only; resolution is sequential).
* **No self-collision culling.** Neighbouring triangles of a flat or gently curved region are tested every substep although they cannot collide (section 13). A bounding volume hierarchy with **normal cones** (Provot 1997; Volino and Magnenat-Thalmann 1994) skips whole regions whose normals all point roughly the same way. The cloth's topology never changes, so such a hierarchy can be built once and refitted each step. Connectivity-based culling (Tang et al. 2008) removes most of the remaining adjacent pairs, and PSCC (Tang et al. 2018) brings normal cones to spatial hashing. The Roadmap (0.3) plans a refitted BVH benchmarked against the hash.

**Noticed in the current code:**

* **Scene 1 is a horizontal sheet** ([L275](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L275)), but two comments still describe the old vertical one: [L268](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L268) ("both scenes start as a vertical strip") and [L312–314](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L312-L314).
* **The ripple no longer helps scene 1.** [L320](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L320) adds `0.03·sin(...)` to **z**. For the old vertical sheet that was out of plane, which made the cloth buckle into folds when it landed. For the horizontal sheet, z lies *in* the cloth's plane, so the ripple now only shifts particles sideways and no longer seeds folds. To keep the original purpose, apply it to y instead: `x.y += 0.03f*sin(7.0f*fx + 5.0f*fy);`.

---

## 16. Suggested reading order and references

**Reading order in the code:**

1. [L26–47](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L26-L47): the header comment
2. [L1138–1154](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1138-L1154): `StepPhysics`, to see where everything is called
3. [L535–554](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L535-L554): the collision representation
4. [L794–804](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L794-L804), then [L742–791](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L742-L791): the cubic and its roots
5. [L858–917](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L858-L917): the vertex–triangle test (then edge–edge, [L920–979](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L920-L979), is the same pattern)
6. [L1047–1077](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1047-L1077): the response
7. [L1081–1136](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1081-L1136): the driver and the fail-safe
8. [L556–739](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L556-L739): the broad phase, last, since it is "just" acceleration
9. [L981–1042](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L981-L1042): the substep box test and `DetectCollisions`
10. [L1293–1362](https://github.com/mmmovania/opencloth/blob/f764c83/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1293-L1362): the debug view, with the demo running and **D** pressed

**References:**

* R. Bridson, R. Fedkiw, J. Anderson. *Robust Treatment of Collisions, Contact and Friction for Cloth Animation.* SIGGRAPH 2002. The basis of this demo: coplanarity cubic, proximity plus CCD, rigid impact zones.
* X. Provot. *Collision and Self-Collision Handling in Cloth Model Dedicated to Design Garments.* Computer Animation and Simulation 1997. The original coplanarity formulation and impact zones.
* C. Ericson. *Real-Time Collision Detection.* Morgan Kaufmann, 2005. `ClosestOnTriangle` (section 5.1.5) and `ClosestOnSegments` (section 5.1.9).
* M. Teschner et al. *Optimized Spatial Hashing for Collision Detection of Deformable Objects.* VMV 2003. The hash function and the hashed grid.
* M. Müller et al. *Position Based Dynamics.* VRIPHYS 2006 / the "Realtime Physics" course notes. The constraint projection used in `ResolveCollision`.
* M. Tang, R. Tong, Z. Wang, D. Manocha. *Fast and Exact Continuous Collision Detection with Bernstein Sign Classification.* SIGGRAPH Asia 2014. The Bernstein idea behind the quick rejection, taken much further.
* T. Brochu, E. Edwards, R. Bridson. *Efficient Geometrically Exact Continuous Collision Detection.* SIGGRAPH 2012. Exact CCD without floating point tolerances.
* H. Wang. *Defending Continuous Collision Detection against Errors.* SIGGRAPH 2014. Why the tolerances matter and how to choose them.
* D. Harmon et al. *Robust Treatment of Simultaneous Collisions.* SIGGRAPH 2008. A less invasive alternative to rigid impact zones.
* M. Teschner et al. *Collision Detection for Deformable Objects.* Computer Graphics Forum 2004. Survey: bounding volume hierarchies (refitting) against spatial subdivision and hashing, and self-collision culling.
* P. Volino, N. Magnenat-Thalmann. *Efficient Self-Collision Detection on Smoothly Discretized Surface Animations using Geometrical Shape Regularity.* Eurographics 1994. Culling self-collision tests in smooth regions.
* M. Tang, S. Curtis, S.-E. Yoon, D. Manocha. *Interactive Continuous Collision Detection between Deformable Models using Connectivity-Based Culling.* SPM 2008 (TVCG 2009). Continuous normal cones and orphan sets.
* M. Tang, Z. Liu, R. Tong, D. Manocha. *PSCC: Parallel Self-Collision Culling with Spatial Hashing on GPUs.* I3D 2018. Normal cones combined with spatial hashing.
