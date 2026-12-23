How OpenCloth keeps cloth out of obstacles and out of itself, since 0.3. All solvers share one collision pipeline in the core library (`core/`), with the same code in JavaScript for the web (`web/app/collision.js`):

```
particle boxes → broad phase → candidate pairs → narrow phase / CCD → contacts → the solver applies them
```

Every part comes with a test, and the stability tests fail if the cloth ever passes through itself. This page explains each step and why it is built the way it is. The step-by-step history is in [[PBD Self-Collision with CCD]] (the 0.1 demo this grew out of) and the [[CCD Code Walkthrough]].

| | | |
|:---:|:---:|:---:|
| ![A falling ribbon coiled into a pile](images/self-collision-ribbon-pile.jpg) | ![Ten sheets stacked over a sphere](images/self-collision-ten-sheets.jpg) | ![A cylinder winding up a ribbon sling](images/self-collision-sling.jpg) |
| self-collision | stacking | moving obstacles and friction |

## Contacts: one representation

`opencloth/contact.h`. A contact is up to four particles `i[k]` with weights `w[k]` and a unit normal `n`, such that the separation of the two sides along `n` is

```
s = n · Σ w[k] x[i[k]]
```

and the contact is met when `s` reaches the thickness. Three kinds fit this one form:

| contact | particles | weights |
|---|---|---|
| a particle and an obstacle | 1 | `{ 1 }`, plus the `target` the obstacle puts it at and the obstacle's `velocity` there |
| vertex p and triangle (a, b, c) | 4 | `{ 1, -u, -v, -t }`, with u a + v b + t c the closest point |
| edge (p1, p2) and edge (q1, q2) | 4 | `{ -(1-s), -s, 1-t, t }`, with s and t the closest points |

Because every solver reads the same `Contact`, comparing two solvers on a scene compares the solvers, not two collision codes. The responses work on the solvers' own arrays:

* `ApplyContactPosition`: moves the particles along `n` until the separation is the thickness (an obstacle's contact: to its target), each by its share of the inverse masses, and at most `max_correction`. The position solvers (PBD) use this.
* `ApplyContactVelocity` and `ApplyContactVerlet`: remove the velocity into the contact and reduce the sliding by the friction (or stop it, as the 0.1 demos did). The force-based solvers use these.
* `ApplyContactPositionFriction`: Coulomb friction for position solvers. The sliding over the surface in a step, relative to the obstacle's own motion, shrinks by up to friction × how far the contact pushed the particle out; all of it while shorter, so the particle sticks. A spinning sphere then carries the cloth along with it, and cloth rests on a slope.

## Broad phase: which pairs to test

`opencloth/broad_phase.h`. A cloth of n particles has about n² vertex–triangle and edge–edge pairs, and almost none of them are close. Every particle gets a box (where it starts the step and where it ends, grown by a margin), every triangle and edge the box of its particles, and the broad phase finds the pairs whose boxes overlap. Two broad phases find exactly the same pairs (the tests check both against testing all pairs):

* **BVH, refitted** (`BvhBroadPhase`): a bounding volume hierarchy over the triangles and one over the edges, built once by splitting at the median of the longest axis, then only refitted (the boxes recomputed bottom-up) every step. Cloth bends but never tears, so triangles stay next to their neighbours and the tree stays good. Vertex–triangle pairs come from each particle's box against the triangles' tree, edge–edge pairs from the edges' tree walked against itself (`Bvh::SelfPairs`), each pair found once.
* **Spatial hash** (`HashBroadPhase`): every box is entered into the cells of a uniform grid it overlaps; the cells are hashed into a table and sorted by a counting sort. This is the 0.1 demo's method.

`bench_broad_phase` compares them (times on one core; the pair counts are the same for both):

| cloth, 80 × 80 quads | BVH, refitted | BVH, rebuilt | spatial hash |
|---|---|---|---|
| draping over the ellipsoid | 16.6 ms | 22.7 ms | 16.6 ms |
| pushed into folds | 28.4 ms | 26.4 ms | 23.7 ms |
| rolled up, layers 5 cm apart | 31.3 ms | 38.0 ms | 41.8 ms |

They are close. The hash wins on open cloth (it has no tree to walk); the refitted BVH wins once layers of cloth fill the hash's cells, which is the case self-collision is for. Both stay, behind one interface: "broad phase" in the app's panel switches between them. The full table is in [core/README.md](https://github.com/mmmovania/opencloth/blob/master/core/README.md#which-broad-phase).

![The web app with the boxes of one level of the BVH drawn over the cloth](images/web-app.jpg)

"show BVH" in both apps (B in `demos/self_collision`) draws one level of the triangles' tree, from the root's single box down to the leaves, the triangles' own boxes.

## Narrow phase and CCD: does the pair meet?

`opencloth/proximity.h` and `opencloth/ccd.h`.

**Proximity.** `VertexTriangleProximity` and `EdgeEdgeProximity` find the closest points (Ericson, *Real-Time Collision Detection*) and give a contact when they are closer than the thickness. When they nearly touch, the direction between them is only rounding, so the normal falls back to the triangle's (or the two edges') normal; it is turned to the side the pair started on.

**Continuous collision detection.** Proximity at the end of a step is not enough: a vertex moving faster than the thickness passes through a triangle between two steps without ever being close at a step. Over a step every particle moves on a straight line, so the four points of a pair are coplanar at the roots of a cubic in t (`CubicRoots`), and the pair meets if, at such a root, the vertex is inside the triangle (or the two edges' closest points touch). In order of cost:

1. **Separating axis.** Along the triangle's normal (or the cross product of the two edges) at the start, if the start and end positions of one side and of the other never come within the thickness, they cannot meet. Every point moves on a line, so it stays in its interval. This rejects most pairs with a few dot products.
2. **Proximity at the end**, as above.
3. **The cubic**, with Bernstein rejection: on [0, 1] the cubic lies within the convex hull of its Bernstein coefficients, so if all four have one sign there is no root. Otherwise the interval is split at the cubic's extrema into monotonic pieces and each piece is bisected. All of it is in double, whatever `Real` is: the cubic is sensitive to rounding.
4. **A backup for nearly coplanar motion**, where the cubic is close to zero everywhere: the vertex changed sides of the triangle while close to it and over it (or the edge changed sides of the other edge). Nearly parallel edges have no meaningful side, since their cross product turns at random; for them the vertex–triangle tests see the crossing instead.

The contact's normal always points to the side the pair started on, which is free of intersections.

## The self-collision step

`SelfCollision` (`opencloth/ccd.h`), on positions `x0` (the start of a step, free of intersections) and `x1` (where the solver put the particles):

1. **Resolve passes.** Detect every pair meeting on the way or ending closer than the thickness, then apply the contacts a few times (`sweeps`, forwards then backwards, so that their order does not push the cloth one way). The broad phase runs once for all the passes.
2. **Rigid impact zones** (#36, since 0.5; Provot 1997, Bridson, Fedkiw and Anderson 2002). The particles of each pair that still crosses are merged into a zone (union-find), and each zone moves over the step as one rigid body, from its start positions, with its particles' mean motion and the rotation of their angular momentum: a rigid zone cannot cross itself, and the momentum is kept. Zones that still cross another merge with it and move again, at most `zone_iterations` (20) times. A zone holding a pinned or held particle stays where it started. `impact_zones` turns them off.
3. **The fail-safe.** Whatever still crosses goes back to its start, which is free of intersections, and again until nothing crosses. `frozen` says which particles went back. In the [[Contact Benchmarks]] the zones leave it nothing to do.

The cloth can therefore never pass through itself. The stability tests check this after every step with `CountIntersections` (#48), and PBD and XPBD with self-collision must have none.

## One collision pass for every method

`CollisionPass` (`opencloth/collision_pass.h`) puts the obstacles, self-collision and CCD into one pass that any integrator can run between where the particles were at a step's start (`x0`) and where it put them (`x`). The **Collision** panel of both apps (`web/app/collision.js` in the browser) turns it on for every CPU method but IPC with two checkboxes, **self-collision** and **CCD**; the contact scenes ([[Contact Benchmarks]]) turn both on. It replaces "PBD + self-collision" and the methods' own self-collision checkboxes.

1. **The obstacles**: the caller's contacts (the ground, the ellipsoid or a sphere, a still shape, a funnel), with Coulomb friction on how far a particle slid along them since `x0`.
2. **Self-collision**: the pairs of the cloth closer than the thickness (`SelfCollision::Gather`) pushed apart a few times, the obstacles' contacts applied again after each time, so that a stack does not push its bottom layer into the ground, then Coulomb friction between the layers (`ApplyGatheredFriction`). The pushes and that friction can move a particle that was clear of an obstacle into it, so the obstacles' contacts are found again afterwards.
3. **CCD**: the resolve passes, the impact zones and the fail-safe above on the motion from `x0` to `x`; the obstacles' contacts are also found along the paths (a mesh's triangle crossed in a step). If its pushes moved a particle into an obstacle, it goes back onto it and the motion is checked once more.

The **position-based** methods (PBD, XPBD, SBD, VBD, AVBD, PD, ESIC) run it in every substep on the solver's end positions, before the velocities come from the positions (VBD without the obstacles' friction: its solve has its own). PBD, XPBD and SBD leave the ground to it, so that the ground has its friction: their own projections put a particle back on the ground without any. PBD and SBD take ten substeps in the contact scenes, so that the pass sees their motion in small steps.

The **force-based** methods (explicit and semi-implicit Euler, the Runge-Kutta methods, Verlet, implicit Euler, IMEX, corotated FEM) take many small substeps for stability, up to 156 a frame, and pushing positions apart once a frame after them tore a twisted ribbon (404 % to 1184 % stretch). Their self-collision is on the velocities instead, as Bridson, Fedkiw and Anderson (2002) made it for force-based integrators:

1. At the step's start, `CollisionPass::GatherAhead` gathers the pairs that may come within the thickness over the step, on the straight paths that the velocities and gravity give, and again every **gather every** substeps (8, and at least eight times a 1/60 s frame), on the paths over twice that. Gathered once a step, the pairs went stale over a hundred-odd substeps: the twisted ribbon's folds tightened into pairs nobody watched, and it crumpled. Gathered again, every force-based method keeps the ribbon a clean twisted rope; implicit Euler and corotated FEM also take 16 substeps in the contact scenes, as their contacts are outside their solves.
2. After every substep, `ApplyVelocities` finds each gathered pair's closest points and normal again and stops its approach at the thickness: an inelastic impulse on its relative normal velocity (a pair already inside comes out over 20 ms, not over a number of substeps, which for an explicit method would be a kick of metres a second), Coulomb friction on its sliding, and its positions moved to match. The pairs are swept Jacobi-style, a particle in several pairs taking their average: one pair after another, two sheets meeting pushed each other's particles on and parted faster than they met.
3. At the step's end, the pass without its self-collision stage runs the CCD on the step's motion as the fail-safe, and its correction goes into the velocities (Verlet: into its last positions).

Their held particles (the twisted ribbon's ends) move in every substep too. In every method the thickness is at most a fifth of the cloth's spacing: on a ribbon of 2.5 cm quads, 1 cm made the flat cloth's neighbours count as close pairs.

### Stacking: contacts inside the iterations

Applied only after the solver, the passes cannot hold a stack of cloth. A layer resting on another is pushed down again by gravity and the constraints every step, the stack sinks into itself, and the fail-safe freezes particles in mid-air. In the ten-sheet scene this put back 42 000 particles. Two changes fixed it:

* **Gathered pairs.** After predicting, `Gather(x0, x1, margin)` finds the pairs closer than twice the thickness once a substep. `ApplyGathered()` keeps them apart inside PBD's iterations, together with the constraints, the ground and the obstacles, so that the solver finds positions where all of them hold.
* **Friction between layers** (`ApplyGatheredFriction`): Coulomb's, with the deeper of each pair's depth and all `ApplyGathered()`'s pushes on it since `Gather()` (up to a thickness) as its normal force, applied in a few sweeps that share each pair's budget. Without it the top sheets slide off a stack; with too little sweeping the friction is too weak to hold them.

The particles put back in the ten-sheet scene dropped to none. `demos/self_collision` steps this way: predict, gather, ten iterations of constraints + ground + obstacles + gathered pairs, friction, `Resolve()`, finish.

**The normal force of the friction (23 December 2026).** A particle's friction with an obstacle goes with the deepest of how far the prediction took it inside, all the pushes out of it over the iterations (`Constrain()`), and the obstacles' pushes during the self-collision. A pair's goes with the deeper of its depth and its pushes apart, those up to a thickness. Counted from the depth alone, a stack's lower layers got none of the weight above them, and slid off the spinning sphere.

### Predictive contacts (#34)

PBD, XPBD and SBD project their constraints in iterations, and contacts applied only after them are undone by the next substep's iterations, or push the result apart afterwards. `CollisionPass::Predict(x0, x1)`, after the solver predicts x1, finds the obstacles' contacts and the cloth's pairs within twice the thickness; `Constrain()`, called from the solvers' `after_iteration` hook, keeps them in every iteration, one-sided (an obstacle's contact as the plane through its target: putting the particle at the target pinned it there for the step). `Apply()` afterwards pushes the pairs once more, applies the friction (the obstacles' with the depth the prediction had: the iterations kept the particles out, so the end positions have no depth left) and runs the CCD. A sheet falling at 1 m/s onto another comes to rest the thickness above it with nothing left for the CCD (`test_collision_pass`). The panel's **predictive** turns it off.

### Untangling (#37)

The CCD keeps a clean cloth clean, but a cloth already through itself (dragged through, a method that tore it, self-collision turned on late) stays tangled: the CCD needs a start free of intersections, and the self-collision's normals point the wrong way where it is not. `Untangle()` (`ccd.h`) is the global intersection analysis of Baraff, Witkin and Kass ("Untangling cloth", SIGGRAPH 2003): the edges that cross a triangle (`FindIntersections`) cut the cloth, the particles are flood-filled into regions that do not cross a cut edge, and in each piece every region but the largest has gone through. A crossing edge's end in such a region is moved back through the triangle to its other end's side, the thickness beyond it; where the intersection curve runs off the cloth's border, no region is enclosed and the shallower end goes back, the shorter way. One round a step; the cloth's constraints carry the rest of a region along. The collision pass untangles a step that starts tangled instead of running the self-collision and the CCD, until the cloth is free. A patch of a sheet pushed 3 cm through another (48 crossings) is free after 2 rounds; the border row pushed through (32 crossings) after 1.

### Seeing it

The Collision panel's **show** row draws what the pass does: the close pairs (yellow lines between each pair's closest points), each rigid impact zone of the last step that had one in its colour (its particles and edges), the untangling (the cut edges red, the regions that went through orange, the particles moved back white), the last two held a second, and one level of the BVH.

### Speed

The narrow phase dominates, and most candidate pairs are rejected early, so the work was in rejecting them more cheaply. The changes were: the broad phase run once per resolve instead of once per pass; tight motion boxes and the separating-axis test before the cubic; `Box::Add` inline; the edges' tree walked against itself; and the resolve passes reduced to two with sweeps. Together they took the ten-layer benchmark from 131 s to 18 s.

## Still shapes: meshes and distance fields

`opencloth/mesh_collider.h` (#30). Obstacles other than the ground, the ellipsoid, spheres and capsules:

| | `MeshCollider` | `SdfCollider` |
|---|---|---|
| shape | any triangle mesh (OBJ, `BoxMesh`, `TorusMesh`, joined with `Append`), open or closed | signed distances on a grid, trilinear in between; from a function (`BoxSdf`, `TorusSdf`, `SphereSdf`) or from a closed mesh |
| test | a BVH over the triangles; contact if the particle ends closer than the thickness, or its path from `x0` crossed a triangle | one lookup; contact if the distance is below the thickness, pushed out along the gradient |
| fast particles | caught: a path through a thin wall is a crossing | can cross a part thinner than its step |
| cost | grows with the triangles near the particle | the same for any shape; memory grows with the grid |

A field built from a mesh takes the distance to the nearest triangle (`Bvh::Nearest`) and the sign from how often a ray from the point crosses the mesh. Both colliders give the same obstacle contacts, so the friction functions take them.

**Sharp edges need a margin.** Particles are kept off the shape, but the cloth's triangles between them are not, so a table's edge cuts through the cloth if the margin is much smaller than the particle spacing. Keeping half the spacing off it hides this.

| | |
|:---:|:---:|
| ![A cloth on a table, a triangle mesh](images/shape-table.jpg) | ![A cloth on a torus, a distance field](images/shape-torus.jpg) |
| a table: a triangle mesh (`demos/self_collision`, key 9) | a torus: a distance field built from its mesh (key 0) |

In both apps, "still shape" in the Scene panel puts the table or the torus under the cloth for every CPU method (`--shape N` in the C++ app, `?shape=N` on the web); the GPU methods collide with the ellipsoid only.

## Where it is

| | C++ (`core/`) | JavaScript (`web/app/collision.js`) | tests |
|---|---|---|---|
| contacts | `contact.h` | `makeContact`, `applyContact*` | `test_contact` |
| narrow phase | `proximity.h` | `vertexTriangleProximity`, `edgeEdgeProximity` | `test_contact` |
| broad phase | `broad_phase.h` | `Bvh`, `BvhBroadPhase`, `HashBroadPhase` | `test_broad_phase`, `bench_broad_phase` |
| CCD, self-collision | `ccd.h` | `vertexTriangleCcd`, `edgeEdgeCcd`, `SelfCollision` | `test_ccd`, `test_stability` |
| meshes and fields | `mesh_collider.h` | `MeshCollider`, `SdfCollider` | `test_mesh_collider` |
| impact zones, untangling | `ccd.h` | `SelfCollision.resolve`, `findIntersections`, `untangle` | `test_ccd`, `test_collision_pass` (`test_collision_pass.mjs`) |
| the collision pass | `collision_pass.h` | `CollisionPass` | `test_collision_pass` |
| contact scenes | `contact_scenes.h` | `contact_scenes.js` | `test_contact_scenes` |

The web tests (`web/app/test_collision.mjs`, `test_stability.mjs`) run the same checks on the JavaScript. To see it all:

* `demos/self_collision`: ten scenes (falling ribbon, spinning sphere, ten sheets, cloth on cloth, twisting ribbon, ribbon between two cylinders, ribbon sling, the ellipsoid, a table, a torus), also [in the browser](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html); see the [[Gallery]]
* the Collision panel and "still shape" in the [[OpenCloth App]], in C++ and [in the browser](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html)

## Intersection-free by construction

The collision pass repairs what a step did. [[Incremental Potential Contact]] (IPC, #66) makes contact part of the step: a barrier on every contact in the energy that implicit Euler minimises, and a line search that never lets two pieces of cloth meet. It has no collision pass and is the reference the [[Contact Benchmarks]] compare against.

## Not yet

PBD's three layers on the benchmark's spinning sphere turn 239° to 743° with its iterations, the other methods' 563° to 1025° (see [[Contact Benchmarks]]). The GPU methods still collide with the ellipsoid only; collision and self-collision in GLSL are planned for 0.6 (see the [[Roadmap]]).

## References

* D. Baraff, A. Witkin and M. Kass, "Untangling cloth", SIGGRAPH 2003.
* R. Bridson, R. Fedkiw and J. Anderson, "Robust treatment of collisions, contact and friction for cloth animation", SIGGRAPH 2002.
* X. Provot, "Collision and self-collision handling in cloth model dedicated to design garments", Graphics Interface 1997.
* M. Teschner et al., "Optimized spatial hashing for collision detection of deformable objects", VMV 2003; and "Collision detection for deformable objects", Eurographics STAR 2004.
* C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann 2005.
* T. Möller and B. Trumbore, "Fast, minimum storage ray-triangle intersection", Journal of Graphics Tools 1997.

_Last modified: 23 December 2026_
