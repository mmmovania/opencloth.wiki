OpenCloth 0.1 was a set of single-file demos. OpenCloth 0.2 converts to using OpenCloth core library with basic demos. The next releases add collision handling (broad phase, narrow phase, continuous collision detection, robust contact) and current solvers such as XPBD and Vertex Block Descent. All of these share the same collision machinery, so copying it into every demo would leave many diverging versions of the same BVH and CCD code, and methods could not be compared fairly.

OpenCloth therefore grows a small **core library** (since 0.2, see [[Core Library]]), and keeps the single-file demos next to it. A learner can still read one short file per method; the shared machinery lives in core, where it is written and tested once.

Each milestone has a [GitHub milestone](https://github.com/mmmovania/opencloth/milestones) with one issue per item.

## Structure

```
core/              simulation only, no OpenGL: math, cloth mesh, collision, solvers, tests
app/               one showcase application (Dear ImGui + GLFW) hosting every method
demos/             one readable main.cpp per method, built on core
v0.1_demos/        the 0.1 demos, kept as they are
web/               the WebGL demos and the app in the browser
```

Every new method ships as three things: the code in core, a short demo, and a wiki page, the way [[PBD Self-Collision]] and [[PBD Self-Collision with CCD]] were added.

## Design rules

1. **Core never includes OpenGL.** Rendering lives in the app and the demos only. Core stays usable as middleware, can be tested without a window, and can be built for the web later.
2. **Collision is separate from solving.** The pipeline is broad phase → candidate pairs → narrow phase and CCD → contacts, and every solver consumes the same contacts. Comparing XPBD with VBD on the same scene then compares the solvers, not two collision implementations.
3. **Structure of arrays** for particle data (positions, velocities, inverse masses), so the same layout maps to CUDA.
4. **Every feature comes with a test.** Headless regression tests check for NaNs, energy bounds and, once collision is in, that no triangle intersects another after a step.

## Milestones

### 0.2: Foundation (no new physics), released 15 December 2026
* CMake build for Windows, Linux and macOS, next to the Visual Studio solution (done)
* core cloth mesh: particles, edges, triangles, bending pairs, pinned particles, used by every demo (done)
* shared code moved out of the demos: picking and the mouse spring, fixed time stepping, ground and ellipsoid colliders (done; the camera goes into the app)
* explicit Euler, implicit Euler, Verlet and PBD ported to core, checked against the 0.1 demos (done)
* the 0.1 demos moved to `v0.1_demos/`, the WebGL demos to `web/` (done)
* headless regression tests (done: `ctest` runs the core's tests; every method is run without a window and checked for NaNs and bounded energy; git hooks run them before each commit)
* a no-intersection check in the tests (done in 0.3: `CountIntersections` after every step; the methods with self-collision must have none)
* showcase app with a method selector, parameter sliders, pause/reset and timing plots (done, see [[OpenCloth App]])
* the first `demos/` on core: one short program per method (done: [explicit Euler, Verlet, implicit Euler and PBD](https://github.com/mmmovania/opencloth/tree/master/demos), each a `main.cpp` of about 70 lines)

### 0.3: Collision infrastructure, released 16 December 2026 (see [[Collision]])
* broad phase: AABB bounding volume hierarchy with refitting (cloth topology does not change), and a spatial hash, with a benchmark comparing them (done: `broad_phase.h`, `bench_broad_phase`)
* narrow phase: vertex–triangle and edge–edge proximity tests (done: `proximity.h`)
* continuous collision detection moved from the CCD demo into core (done: `ccd.h`, with the self-collision step, contacts kept apart inside PBD's iterations for stacking, and Coulomb friction)
* one contact representation for all solvers: normal, distance, barycentric coordinates, friction (done: `contact.h`; every CPU method uses it)
* collision with triangle meshes and signed distance fields, not only analytic shapes (done: `mesh_collider.h`, and the "still shape" in both apps)
* self-collision on the core: `demos/self_collision` with ten scenes, "PBD + self-collision" in both apps, all of it in the browser too (done)

### 0.4: Solvers
* XPBD, and small-steps XPBD. A small step from PBD, so it is the first test of the core design.
* Vertex Block Descent (Chen et al. 2024): graph colouring and per-vertex Newton steps, with collision through the 0.3 contacts
* optionally Projective Dynamics, which sits between PBD and implicit methods
* corotated linear FEM for cloth (Etzmuss, Keckeisen and Strasser, 2003): triangle elements with their rotation taken out, solved with the implicit Euler of the core; then on the GPU, after Rodriguez-Navarro and Susin (VRIPHYS 2006)

### 0.5: Robust contact
* predictive contacts
* ESIC and other intersection-free contact methods
* rigid impact zones as the fail-safe for CCD
* untangling an already tangled cloth (Baraff et al. 2003, Volino et al. 2006)
* friction for cloth–object and cloth–cloth contact (Coulomb position friction came in 0.3; still to do for the force-based solvers' cloth–cloth contact)
* standard benchmark scenes: drape on a sphere, cloth on a rotating sphere, twisted cloth, cloth through a funnel

### 0.6: GPU
* GPU bounding volume hierarchy (linear BVH, Karras 2012)
* CUDA XPBD and VBD

### 1.0
* stable core API and documentation
* benchmark results for all methods in the wiki

## Later
* hierarchical position based dynamics
* Extended position based dynamics (XPBD)
* Strain based dynamics (SBD)
* Vertex Block Descent (VBD)
* Augmented Vertex Block Descent (AVBD)
* more collision primitives (boxes, convex hulls)
* soft bodies with tetrahedral and hexahedral FEM

_Last modified: 16 December 2026_
