This guide explains `standalone_demos/OpenCloth_PBD_SelfCollision_CCD/main.cpp`, the position based dynamics cloth that cannot pass through itself. It follows the code in the order it runs, with line references, so you can read it side by side with the source.

**Line numbers** such as [L1063](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1063) are links to that line of `OpenCloth_PBD_SelfCollision_CCD/main.cpp` at commit [`7dff264`](https://github.com/mmmovania/opencloth/tree/7dff264), the version this page describes. Later versions of the file may have moved the code, but the links always open this one.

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

The file's own summary is in the header comment, [L26–47](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L26-L47).

---

## 2. Where CCD sits in a substep

`StepPhysics` ([L1343–1379](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1343-L1379)) runs `SUBSTEPS = 4` substeps per 1/60 s frame ([L100](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L100)):

```
StepPhysics(dt)                                   L1343
  candidates_valid = false        // new candidate pairs once per frame   L1345
  for each substep (h = dt/4):
    ComputeForces()               // gravity                              L486
    IntegrateExplicitWithDamping(h)                                        L495
        V += g·h, damping, speed limit, tmp_X = X + V·h, dragged particle
    (scene 2: predict the hanging cylinder's height under gravity)
    UpdateInternalConstraints(h)  // 10 PBD iterations: distance, bending, ground   L727
    the scene's collider (discrete push-out, after the constraints):
        EllipsoidCollision()      // scenes 1 and 4                        L713
        CylinderCollision(h)      // scene 2, with friction                L652
        SphereCollision(h)        // scene 3, with friction                L693
    HandleSelfCollisions(...)     // <-- CCD: fixes tmp_X                  L1286
    Integrate(h)                  // V = (tmp_X - X)/h,  X = tmp_X          L565
    (scene 2: cylinder velocity and angle; scene 3: sphere angle; scene_time += h)
```

Two things to notice:

* **CCD runs last, after every other position correction.** So it checks the *final* motion of the substep. Anything that moved particles earlier (constraints, ground, the ellipsoid, cylinder or sphere) is included in the straight-line motion `X → tmp_X` that it tests.
* **There is no separate velocity response.** `Integrate` ([L565–571](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L565-L571)) derives the velocity from the corrected positions, `V = (tmp_X − X)/h`. When CCD pushes a particle back, its velocity changes accordingly, as usual in PBD. A frozen particle (`tmp_X = X`) gets zero velocity.

---

## 3. The data CCD works on

| Variable | Line | Meaning |
|---|---|---|
| `X` | [L191](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L191) | position at the **start** of the substep. Always collision free. |
| `tmp_X` | [L192](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L192) | position at the **end** of the substep: predicted, then corrected by constraints and by CCD |
| `W` | [L195](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L195) | inverse mass. 0 = pinned or dragged; such a particle is never moved by the response |
| `indices` | [L199](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L199) | three particle indices per triangle |
| `edges` | [L200](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L200) | two particle indices per **unique** edge |
| `thickness` | [L204](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L204) | 0.02 m: the distance CCD keeps between surfaces |
| `spacing` | [L97](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L97), set at [L325](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L325) | grid spacing: 4/30 = 0.133 m (1, hanging cloth), 3.9/78 = 0.05 m (2, ribbon around the cylinder), 3.2/40 = 0.08 m (3, cloth on the sphere), 50.05/500 ≈ 0.1 m (4, falling ribbon) |
| `CCD_ITERATIONS` | [L205](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L205) | 5 resolve passes before the fail-safe |
| `num_contacts`, `num_frozen` | [L206–207](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L206-L207) | statistics shown in the window title ([L1687–1689](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1687-L1689)) |
| `sub_lo`, `sub_hi` | [L781–785](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L781-L785) | each particle's box for the current substep (section 5.6) |
| `debug_view`, `num_rebuilds`, `num_tested`, `broad_ms`, `narrow_ms` | [L787–793](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L787-L793) | the debug view and the timing statistics (section 13) |

**Triangles and edges** are built in `InitScene` ([L442–468](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L442-L468)). Each quad is split into two triangles along alternating diagonals ([L452–460](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L452-L460)), which avoids a directional bias in the folds. For the edges, each quad contributes its top edge, its left edge and its diagonal; the right and bottom borders are added only for the last column and row ([L461–466](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L461-L466)). So every edge appears exactly once:

* 1, hanging cloth (30×30 quads): 31×31 = 961 particles, 1,800 triangles, 3·900 + 30 + 30 = 2,760 edges (30·31 horizontal + 31·30 vertical + 900 diagonals)
* 2, ribbon around the cylinder (4×78): 5×79 = 395 particles, 624 triangles, 1,018 edges
* 3, cloth on the sphere (40×40): 41×41 = 1,681 particles, 3,200 triangles, 4,880 edges
* 4, falling ribbon (2×500): 3×501 = 1,503 particles, 2,000 triangles, 3,502 edges

Unique edges matter: duplicate edges would test every edge–edge pair twice.

---

## 4. One form for every collision: `struct Collision`

[L740–759](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L740-L759). This is the key design choice that keeps the response code short.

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

`n` is oriented so that the separation was **positive at the start** of the substep (`OrientCollision`, [L1050](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1050)). So for every collision the goal is simply: *make the separation at the end at least `thickness`*. `ResolveCollision` (section 8) never needs to know which kind of collision it is handling.

All CCD arithmetic is in **double precision** (`typedef glm::dvec3 dvec3`, [L753](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L753); the helper `D()` at [L801](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L801) converts). The cubic in section 6 is a difference of products of nearly equal numbers, and in float it produced false collisions on nearly flat cloth lying on the ground.

---

## 5. Broad phase: finding candidate pairs

Testing every vertex against every triangle would be 961 × 1,800 ≈ 1.7 million tests per pass. The broad phase reduces that to the pairs that could possibly touch.

### 5.1 One box per particle ([L881–886](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L881-L886))

```cpp
float reach = min(1.5f * glm::length(V[i]) * time, 3.0f * spacing) + margin;
part_lo[i] = glm::min(X[i], tmp_X[i]) - glm::vec3(reach);
part_hi[i] = glm::max(X[i], tmp_X[i]) + glm::vec3(reach);
```

Each particle's box covers its start and its predicted end, plus a `reach`:

* `time` is the time left until the end of the frame (`h · (SUBSTEPS − s)`, passed in at [L1364](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1364)). The box is meant to hold the particle for **all remaining substeps of the frame**, so the candidates can be reused (5.4). `1.5 × speed × time` allows for some acceleration, capped at 3 grid spacings.
* `margin = thickness + 0.25·spacing` ([L878](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L878)): proximity tests reach `thickness` beyond the surface, and the collision response itself moves particles a little.

### 5.2 Boxes of triangles and edges ([L888–895](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L888-L895))

A triangle's box is the union of its three particles' boxes (`UnionBox`, [L809](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L809)), an edge's the union of its two. Because they are built from the *swept* particle boxes, they cover the whole motion, not just one moment.

### 5.3 The spatial hash ([L761–858](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L761-L858))

`BuildHash` ([L829](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L829)) puts every triangle box (and separately every edge box) into all grid cells it overlaps. The cell size is `2·spacing` ([L877](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L877)). Cells are mapped to a table of `2·count + 1` entries by `HashCell` ([L803](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L803)), the usual multiply-and-XOR hash with large primes (Teschner et al. 2003).

The table is built with a **counting sort**, in three passes:

1. count the entries per table slot ([L834–841](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L834-L841)),
2. running sum, so `cell_start[h]` becomes the *end* of slot h ([L843–848](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L843-L848)),
3. fill in, decrementing `cell_start[h]` for each entry ([L850–857](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L850-L857)). Afterwards `cell_start[h]` is the *start* of slot h, and slot h holds `cell_items[cell_start[h] .. cell_start[h+1]−1]`.

This uses two flat arrays and no per-cell lists or allocations, which is why it is fast. Two different cells can share a table slot (hash collisions); that only costs a few extra box tests, never a missed pair.

### 5.4 Collecting the pairs ([L905–941](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L905-L941))

* **Vertex–triangle** ([L906–922](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L906-L922)): for every particle, look up the cells its box overlaps, and for each triangle found:
  * `tri_stamp[t] == id` → this triangle was already seen for this particle (it can be in several cells), skip ([L914–915](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L914-L915));
  * the boxes must really overlap ([L916](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L916)), since sharing a hash slot is not enough;
  * skip triangles the vertex belongs to ([L917](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L917)).
* **Edge–edge** ([L925–941](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L925-L941)): the same with edges, keeping only `f > e` so every pair is reported once ([L932](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L932)), and skipping edges that share a vertex ([L936](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L936)), since those always "touch".

Note that triangles *next to* the vertex (sharing an edge with a triangle that contains it) are still tested. That is correct: a vertex can be pushed through a neighbouring triangle when the cloth folds sharply.

### 5.5 Candidates once per frame ([L773–777](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L773-L777), [L861–868](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L861-L868), [L1296](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1296))

`StepPhysics` sets `candidates_valid = false` once per frame ([L1345](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1345)). The first `HandleSelfCollisions` call of the frame builds the candidates; later substeps reuse them as long as **every particle stays inside its box**, start and end (`InsideBoxes`, [L861](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L861)). If any particle leaves its box, the candidates are rebuilt ([L1296–1299](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1296-L1299) and [L1318–1321](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1318-L1321)). This makes the broad phase cost about once per frame instead of once per substep, and the check keeps it safe.

---

### 5.6 The substep box test ([L781–785](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L781-L785), [L1186–1206](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1186-L1206), [L1226–1227](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1226-L1227), [L1237–1238](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1237-L1238))

The candidates from 5.4 are found with boxes that cover each particle's motion for the **whole frame**. While the cloth moves fast those boxes are large: 40,000–130,000 candidates. But within any one substep, most of those pairs are far apart. Before this test was added, every substep still ran the full narrow phase (the cubic, section 6) on all of them, which was most of the demo's time, even with nothing near a collision.

So `DetectCollisions` now first computes a tight box per particle **for the current substep only** (`UpdateSubstepBoxes`, [L1186–1195](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1186-L1195)):

```cpp
sub_lo[i] = glm::min(X[i], tmp_X[i]) - pad;     // pad = thickness
sub_hi[i] = glm::max(X[i], tmp_X[i]) + pad;
```

and skips a candidate pair if the union of its particles' substep boxes do not overlap (`SubstepBoxesOverlap`, [L1197–1206](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1197-L1206); called at [L1226–1227](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1226-L1227) for vertex–triangle and [L1237–1238](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1237-L1238) for edge–edge).

**Why this is safe.** Every narrow-phase test needs the two primitives to come within `thickness` of each other at some time in the substep:

* the proximity test (7.1) needs them closer than `thickness` at the end;
* a crossing (7.2) needs them to touch;
* the side-flip backup (7.3) needs the vertex within `thickness` of the triangle at the start or the end.

A point of the motion is always inside its particle's substep box, and every box is enlarged by `thickness`. So if two primitives come within `thickness` of each other, their padded boxes overlap. If the boxes are apart, none of the tests can report a collision, and skipping the pair changes nothing.

The boxes are recomputed at the start of every `DetectCollisions` call, so after a resolve pass has moved `tmp_X` they are current again.

**Effect.** About 85% of the candidates are skipped on average, and the demo runs 1.8–2.8× faster (measured on the scenes of the time, before the cylinder and sphere scenes: hanging cloth released onto the ellipsoid 15.6 → 8.9 ms per frame, ribbon 16.2 → 7.9 ms, a corner dragged through the cloth 39.9 → 14.2 ms). An independent triangle–triangle intersection check found no intersections in any of these runs. Rebuilding the candidates every substep with tight boxes instead was also tried, and was slower: the rebuild costs more than it saves.

---

## 6. Narrow phase: the coplanarity cubic

### 6.1 Why coplanarity ([L740–744](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L740-L744))

A vertex can only pass through a triangle at a moment when the vertex and the triangle's three corners lie in one plane. The same holds for two edges: they can only cross when their four end points are coplanar. So the first question is *when are the four points coplanar?*

Four points a, b, c, d are coplanar exactly when the volume they span is zero:

```
f = dot( cross(b−a, c−a), d−a ) = 0
```

### 6.2 It is a cubic in t (`CoplanarityCubic`, [L999–1009](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L999-L1009))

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

That is exactly [L1001–1008](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1001-L1008). For vertex–triangle the call is `CoplanarityCubic(a, b, c, p)` ([L1085](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1085)). For edge–edge it is `(p1, p2, q1, q2)` ([L1147](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1147)).

### 6.3 Finding the roots in [0,1] (`CubicRoots`, [L947–996](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L947-L996))

Only roots between 0 and 1 matter (during this substep). The function works in four stages:

1. **Normalise** ([L948–953](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L948-L953)): divide by the largest coefficient, so the tolerances below do not depend on the scale of the scene. If all coefficients are ~0, the four points stay coplanar during the whole motion (for example a vertex sliding inside the plane of a flat triangle). Then there is no single crossing time, so it returns t = 0, 0.5 and 1 and lets the distance test decide ([L949–952](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L949-L952)).

2. **Quick rejection with Bernstein coefficients** ([L955–960](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L955-L960)). On [0,1] a cubic can be rewritten in the Bernstein basis, and its graph lies inside the convex hull of its four Bernstein coefficients:

   ```
   b0 = c0
   b1 = c0 + c1/3
   b2 = c0 + (2·c1 + c2)/3
   b3 = c0 + c1 + c2 + c3
   ```

   If all four have the same sign, the cubic cannot be zero on [0,1]. This is cheap and rejects most candidate pairs before any root finding (the same idea is the basis of Tang et al. 2014).

3. **Split at the extrema** ([L962–979](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L962-L979)). The derivative `3c3·t² + 2c2·t + c1` has at most two roots. Splitting [0,1] at those that lie inside gives up to three intervals on which the cubic is **monotonic**, so each contains at most one root.

4. **Bisection** ([L981–994](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L981-L994)). On each interval where the sign changes, 50 halvings narrow the root to about 1e-15. Bisection is slower than Newton's method, but it cannot jump out of the interval or diverge, which matters more here. A value of exactly zero at an interval start is reported as a root directly ([L986](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L986)).

The roots are returned in increasing order, so the **first** contact in time is tested first.

---

## 7. Narrow phase: vertex–triangle and edge–edge tests

`TestVertexTriangle` ([L1063–1122](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1063-L1122)) and `TestEdgeEdge` ([L1125–1184](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1125-L1184)) have the same three-part structure. Each returns `true` and fills in a `Collision` when the pair collides.

### 7.1 Part 1: proximity at the end ([L1069–1082](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1069-L1082), [L1131–1144](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1131-L1144))

*Only when `proximity` is true* (the resolve passes; the fail-safe turns it off, see section 9).

First a cheap box check: is the end position of the vertex within `thickness` of the triangle's end box ([L1070–1073](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1070-L1073))? If so, compute the true closest point on the triangle at the end (`ClosestOnTriangle`, [L1013](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1013)) and check the distance ([L1077](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1077)). Closer than `thickness` → collision, with the normal along `p − closest point` ([L1079](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1079)).

This keeps surfaces apart even when they do not cross. Without it, cloth resting on cloth would sit at zero distance, and the next tiny motion would have to be caught by the cubic in its most ill-conditioned case.

### 7.2 Part 2: crossing during the motion ([L1084–1097](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1084-L1097), [L1146–1160](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1146-L1160))

Compute the cubic and its roots. For each root `t` (earliest first), move all four points to time `t` ([L1089](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1089)), find the closest point there, and check whether the vertex actually **touches** the triangle:

```cpp
if(glm::length(pt - q) < 1e-6 + 1e-3*thickness)     // L1092
```

The coplanarity root only says the four points are in one plane; the vertex may be in that plane but outside the triangle. The distance test filters those out. The tolerance (about 2e-5 m) covers the rounding of the root.

On a hit, the normal is the triangle normal at time t ([L1094](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1094)), since at contact `p − q` is zero and has no direction. `OrientCollision` then flips it to the starting side.

Edge–edge is the same with `ClosestOnSegments` ([L1035](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1035)), which returns the parameters `s, t` of the closest points on two segments (Ericson, *Real-Time Collision Detection*, 5.1.9). The normal at contact is `cross(edge1, edge2)`.

### 7.3 Part 3: the side-flip backup ([L1099–1120](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1099-L1120), [L1162–1182](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1162-L1182))

This handles the one case where the cubic cannot be trusted: **tiny motion while the four points are nearly coplanar**. Typically this is cloth lying flat on cloth. All coefficients are then tiny differences of rounded numbers, and the roots can be wrong.

The backup compares which side of the triangle the vertex is on at the start and at the end:

```cpp
s0 = dot(n0/|n0|, p0 − a0);   s1 = dot(n1/|n1|, p1 − a1);    // signed distances, L1106
if(s0*s1 <= 0 && |s0| < thickness && |s1| < thickness)        // side changed, and close   L1107
```

A side change alone is not a crossing: the vertex may have gone around the triangle's edge. So it also requires that the vertex was **over** the triangle at the start or the end. "Over" means its closest point on the triangle is straight below it: the distance to the closest point equals the plane distance ([L1111–1112](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1111-L1112)). For edges, "over" means the closest points lie strictly inside both segments ([L1173–1174](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1173-L1174)).

### 7.4 Closest-point helpers

* `ClosestOnTriangle` ([L1013–1032](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1013-L1032)) is Ericson's region test. It checks the three vertex regions, three edge regions and the face, and returns **barycentric weights** rather than a point, because the weights are exactly what `Collision::w` needs.
* `ClosestOnSegments` ([L1035–1047](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1035-L1047)) handles degenerate segments and parallel edges (`denom ≈ 0`, [L1043](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1043)), then clamps both parameters to [0,1].

### 7.5 Orienting the normal (`OrientCollision`, [L1050–1060](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1050-L1060))

1. Use the contact direction if it has a length, otherwise the fallback (triangle normal or edge cross product).
2. Compute the separation at the **start** of the substep with the same weights ([L1056–1057](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1056-L1057)).
3. If it is negative, flip `n` ([L1058](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1058)).

After this, a positive separation always means "on the side where the pair started". This is how the code knows which way to push without storing any inside/outside information. It is also why the method needs a collision-free start: on an already tangled cloth, the start side is the wrong side.

---

## 8. Collision response: `ResolveCollision`

[L1249–1282](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1249-L1282). The goal is to move the four end positions so that the separation becomes `1.01 × thickness`. The 1% extra keeps the pair from being reported again just because of rounding ([L1259–1261](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1259-L1261)).

This is a PBD constraint projection. The constraint is `C(x) = Σ w_k · dot(n, x_k) − target`, and its gradient with respect to particle k is `w_k · n`. The standard PBD step moves each particle along its gradient, scaled by its inverse mass:

```
Δx_k = s · w_k · invm_k · n
s = (target − separation) / Σ_k (w_k² · invm_k)
```

That is [L1253–1266](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1253-L1266):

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

* **Correction cap** ([L1268–1272](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1268-L1272)): no particle moves more than `0.5·spacing` in one pass. When the other particles cannot move (pinned), the formula can ask a particle with a small weight to move very far; that kick looked like an explosion. The rest is left to the next pass, or to the fail-safe.
* **Never into the ground** ([L1275–1278](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1275-L1278)): if the correction would push a particle below y = 0, its vertical part is clipped. Otherwise the ground collision of the next substep would push the particle straight up again, possibly through the layer lying on top of it.
* **`moved` flags** ([L1280](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1280)): every particle this pass touched is marked, so the next pass only retests pairs that involve a moved particle (section 9).

Collisions are resolved **one after another** (Gauss–Seidel), each seeing the corrections of the earlier ones.

---

## 9. The driver: `HandleSelfCollisions` and the fail-safe

[L1284–1341](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1284-L1341). Called once per substep, after all other corrections.

### 9.1 Resolve passes ([L1291–1308](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1291-L1308))

```
moved = all 0
for pass = 0 .. CCD_ITERATIONS-1:
    rebuild candidates if needed (first time this frame, or a particle left its box)
    DetectCollisions(proximity = true, only_moved = pass > 0 && not rebuilt)
    if no collisions: return              // clean: done
    moved = all 0
    ResolveCollision on every collision   // marks moved particles
```

`DetectCollisions` ([L1208–1247](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1208-L1247)) runs the narrow phase over the candidates. Each candidate goes through two cheap checks first:

1. With `only_moved`, it skips any pair none of whose four particles moved in the last pass ([L1224–1225](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1224-L1225), [L1235–1236](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1235-L1236)). Those pairs had no collision before, and nothing about them changed. In practice the passes after the first only test a small fraction of the candidates.
2. The substep box test (section 5.6, [L1226–1227](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1226-L1227), [L1237–1238](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1237-L1238)).

Only pairs that pass both reach `TestVertexTriangle` / `TestEdgeEdge`. The function also counts the tested pairs for the window title ([L1244–1245](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1244-L1245)), records which pairs were tested for the debug view ([L1214–1218](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1214-L1218)), and adds its time to `narrow_ms` ([L1246](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1246)).

### 9.2 The fail-safe ([L1310–1340](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1310-L1340))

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

Frozen particles get zero velocity in `Integrate` (`tmp_X = X`). That is the "stuck for a moment" effect mentioned in the header comment ([L45–47](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L45-L47)). The window title shows how many particles were frozen in the last substep.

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
   * from the resolve loop, when a full detection pass, with proximity, finds nothing ([L1303–1304](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1303-L1304)), or
   * from the fail-safe, when a crossing-only detection finds nothing new to freeze ([L1338–1339](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1338-L1339)).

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

**Speed limit** ([L535–542](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L535-L542)): no particle moves more than one grid spacing per substep (`spacing/h`, 32 m/s for the hanging cloth). Long motions make big swept boxes, so more candidates, and the cubic becomes less well conditioned. One spacing per substep is far faster than any normal cloth motion, so you only notice it with violent dragging.

**Dragging** ([L552–562](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L552-L562), mouse handling [L1388–1468](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1388-L1468)):

* On mouse down, the picked particle's inverse mass is set to 0 ([L1408–1409](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1408-L1409)), so constraints and collision responses never move it. Its neighbours give way instead.
* The mouse sets `drag_target` ([L1462](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1462)), and the particle moves towards it by **at most half a spacing per substep** ([L558](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L558)), *by setting `tmp_X`*. It goes through the same CCD as everything else, so dragging a corner into the cloth is stopped at the cloth (the dragged particle cannot move, so the particles it would cross are pushed away, or frozen).
* On release, its inverse mass is restored ([L1430](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1430)).

---

## 13. The debug view and the statistics

**D** ([L1503–1506](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1503-L1506)) cycles `debug_view` through four states (names at [L789](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L789)). `DrawBroadPhaseDebug` ([L1543–1599](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1543-L1599)) draws the view with the depth test off, so the structure shows through the cloth. It is called from `OnRender` at [L1774](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1774), after the cloth.

| View | What it draws | Code |
|---|---|---|
| off | nothing | |
| hash grid cells | every grid cell of the triangle hash that holds at least one triangle box, coloured blue (one triangle) to red (the most crowded cell). It recomputes the cells from `tri_lo`/`tri_hi` with `CellRange`, counting triangles per cell in an `unordered_map`. The hash itself maps these cells to a table of 2·triangles+1 slots; the view shows the cells, not the slots. | from [L1556](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1556) |
| particle boxes | each particle's box for the frame, `part_lo`/`part_hi` (yellow). These are the boxes of 5.1: watch them grow when the cloth moves fast. | from [L1576](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1576) |
| candidate pairs | one line per candidate: vertex to triangle centre, and edge centre to edge centre. Bright (orange for vertex–triangle, magenta for edge–edge): passed the substep box test and went to the narrow phase. Dark: skipped by it. | from [L1580](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1580) |

`BoxLines` ([L1533–1541](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1533-L1541)) emits the twelve edges of a box inside a `glBegin(GL_LINES)` block.

The **window title** ([L1687–1689](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1687-L1689)) shows, per frame:

* `contacts`, `frozen`: collisions found in the first pass, and particles frozen by the fail-safe, in the last substep;
* `broad: n rebuild(s) x ms`: how often `FindCandidates` ran this frame and how long it took (`num_rebuilds++` at [L876](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L876), time added at [L943](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L943));
* `candidates`, `tested`: the candidate pairs, and how many passed the box tests in the first pass of the last substep;
* `narrow: x ms`: time in `DetectCollisions` this frame.

The counters are reset at the start of each frame in `StepPhysics` ([L1346–1347](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1346-L1347)). `NowMs` ([L795–799](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L795-L799)) reads `QueryPerformanceCounter` in milliseconds.

**Reading the numbers.** While the hanging cloth hangs still, about 6,000 pairs are tested every substep even though nothing can collide. They are triangles one or two grid spacings apart in the flat cloth, so close that no box test can skip them. Skipping those needs self-collision culling with normal cones (section 15).

---

## 14. Parameters you can tune

| Parameter | Where | Value | Effect of increasing it |
|---|---|---|---|
| `thickness` | [L204](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L204) | 0.02 m | Surfaces rest further apart. More robust, but folds look thicker and more pairs are in proximity. |
| `CCD_ITERATIONS` | [L205](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L205) | 5 | Fewer frozen particles in hard cases, more time per substep. |
| `SUBSTEPS` | [L100](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L100) | 4 | Shorter motions per substep: easier collisions, more cost. |
| speed limit | [L537](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L537) | `spacing/h` | Allows faster motion, larger boxes, more candidates. |
| drag speed | [L558](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L558) | `0.5·spacing` per substep | Snappier dragging, more fail-safe freezing in hard drags. |
| correction cap | [L1271](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1271) | `0.5·spacing` | Fewer passes needed, but risk of visible kicks. |
| hash cell size | [L877](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L877) | `2·spacing` | Fewer cells per box, but more primitives per cell. |
| box margin | [L878](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L878) | `thickness + 0.25·spacing` | Candidates stay valid longer, but there are more of them. |
| touch tolerance | [L1092](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1092), [L1155](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1155) | `1e-6 + 1e-3·thickness` | Catches more borderline touches; too large reports false collisions. |
| substep box padding | [L1190](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1190) | `thickness` | Must be at least the thickness to stay safe (5.6); larger only tests more pairs. |

---

## 15. Limitations, and things noticed while writing this

**Known limitations** (also on [[PBD Self-Collision with CCD]]):

* **No friction in self-contact.** The response only acts along the normal, so cloth slides freely on cloth.
* **The fail-safe freezes instead of solving.** Rigid impact zones (Provot 1997; Bridson et al. 2002) would move a cluster of colliding particles together as one rigid body, keeping its momentum instead of stopping it. That is on the Roadmap (0.5).
* **The colliders are not part of CCD.** `EllipsoidCollision` ([L713](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L713)), `CylinderCollision` ([L652](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L652)) and `SphereCollision` ([L693](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L693)) only push end positions out of their shape. A particle moving fast enough could pass through a collider within one substep; the speed limit makes that unlikely at these sizes.
* **Single-threaded.** The narrow phase over the candidates is independent per pair and would parallelise well (detection only; resolution is sequential).
* **No self-collision culling.** Neighbouring triangles of a flat or gently curved region are tested every substep although they cannot collide (section 13). A bounding volume hierarchy with **normal cones** (Provot 1997; Volino and Magnenat-Thalmann 1994) skips whole regions whose normals all point roughly the same way. The cloth's topology never changes, so such a hierarchy can be built once and refitted each step. Connectivity-based culling (Tang et al. 2008) removes most of the remaining adjacent pairs, and PSCC (Tang et al. 2018) brings normal cones to spatial hashing. The Roadmap (0.3) plans a refitted BVH benchmarked against the hash.

**Noticed in the current code:**

* **Scene 1 is a horizontal sheet** ([L352](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L352)), but the comment before the ripple ([L399–401](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L399-L401)) still calls it a strip that "buckles into folds when it lands", which was true of the old vertical sheet.
* **The ripple no longer helps scene 1.** [L407](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L407) adds `0.03·sin(...)` to **z**. For the old vertical sheet that was out of plane, which made the cloth buckle into folds when it landed. For the horizontal sheet, z lies *in* the cloth's plane, so the ripple now only shifts particles sideways and no longer seeds folds. To keep the original purpose, apply it to y instead: `x.y += 0.03f*sin(7.0f*fx + 5.0f*fy);`.
* **Scene 4's comments describe the old ribbon.** [L318](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L318) says "0.3 m wide and 10 m long", [L357](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L357) "hanging from 12 m down to 2 m" and [L235](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L235) "starts 12 m up", but the ribbon is now 0.4 × 50 m (2 × 500 quads) and hangs from 52 m down to 2 m.
* **The ellipsoid is invisible in scene 4.** It is no longer drawn there ([L1728](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1728)), but still collides ([L1357–1358](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1357-L1358)), so a ribbon that drifts into it is stopped by something the viewer cannot see. The ribbon falls at z = 1.8 m, just in front of it. Drawing it again, or leaving it out of the collision test, would make the two agree.
* **Leftovers of the removed twisting ribbon (scene 5).** [L370](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L370), [L431](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L431) and [L489](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L489) still test `scene == 5` and mention `DrivenEndPosition`, which no longer exists. They never run, but can go.

---

## 16. Suggested reading order and references

**Reading order in the code:**

1. [L26–47](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L26-L47): the header comment
2. [L1343–1379](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1343-L1379): `StepPhysics`, to see where everything is called
3. [L740–759](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L740-L759): the collision representation
4. [L999–1009](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L999-L1009), then [L947–996](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L947-L996): the cubic and its roots
5. [L1063–1122](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1063-L1122): the vertex–triangle test (then edge–edge, [L1125–1184](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1125-L1184), is the same pattern)
6. [L1252–1282](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1252-L1282): the response
7. [L1286–1341](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1286-L1341): the driver and the fail-safe
8. [L761–944](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L761-L944): the broad phase, last, since it is "just" acceleration
9. [L1186–1247](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1186-L1247): the substep box test and `DetectCollisions`
10. [L1530–1599](https://github.com/mmmovania/opencloth/blob/7dff264/OpenCloth_PBD_SelfCollision_CCD/main.cpp#L1530-L1599): the debug view, with the demo running and **D** pressed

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
