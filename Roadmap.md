OpenCloth 0.1 was a set of single-file demos. OpenCloth 0.2 converts to using OpenCloth core library with basic demos. The next releases add collision handling (broad phase, narrow phase, continuous collision detection, robust contact) and current solvers such as XPBD and Vertex Block Descent. All of these share the same collision machinery, so copying it into every demo would leave many diverging versions of the same BVH and CCD code, and methods could not be compared fairly.

OpenCloth therefore grows a small **core library** (since 0.2, see [[Core Library]]), and keeps the single-file demos next to it. A learner can still read one short file per method; the shared machinery lives in core, where it is written and tested once.

Each milestone has a [GitHub milestone](https://github.com/mmmovania/opencloth/milestones) with one issue per item.

## Structure

```
core/              simulation only, no OpenGL: math, cloth mesh, collision, solvers, tests
app/               one showcase application (Dear ImGui + GLFW) hosting every method
demos/             one readable main.cpp per method, built on core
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

### 0.4: The 0.1 methods on the core, released 17 December 2026
Every 0.1 method on the core, in both apps and with a demo, checked against the 0.1 demo it comes from. Two of the 0.1 methods are not cloth but volumes (the corotated FEM demo is a tetrahedral soft body, the meshless FEM demo a block of points), so the core also gets volumetric bodies.

* semi-implicit (symplectic) Euler, next to explicit Euler (done, see [[Semi-Implicit Euler]])
* IMEX (Desbrun, Schröder and Barr 1999): the precomputed implicit filter and the explicit rotation correction (done, see [[IMEX Integration]])
* a shared energy and constraint layer: springs, triangle and tetrahedron elements and bending, each with energy, gradient, Hessian and constraint form, so a material works with every solver and the solvers are compared on the same energies (done, see [[Core Library]])
* volumetric bodies: a tetrahedral mesh, its surface for drawing and collision, a soft-body scene in the app (done)
* corotated linear FEM for tetrahedra (the 0.1 soft body) and for triangles (cloth, Etzmuss, Keckeisen and Strasser 2003), sharing the rotation extraction and the stiffness warping, solved with the implicit Euler of the core (done, see [[Corotated FEM]])
* meshless FEM (Müller et al. 2004): moving least squares shape functions on the 0.1 block of points (done, see [[Meshless FEM]])
* wind: a per-triangle aerodynamic force in the core for every method (the 0.1 `ExplicitEuler_Wind` demo) (done, see [[Wind]])

### 0.45: New solvers, released 20 December 2026 (see [[Solver Comparison]])
Current solvers next to the 0.1 ones, all on the shared energy layer and the 0.3 contacts, so that they can be compared fairly.

* the 0.1 demos leave the repository: `v0.1_demos/`, `opencloth_v0.1.sln`, freeglut and their executables, since every method in them is on the core (they stay in the `v0.4` tag) (done)

* XPBD, and small-steps XPBD (Macklin et al. 2016, 2019). A small step from PBD, so it is the first test of the shared layer. (done, see [[XPBD]])
* strain based dynamics (Müller et al. 2014; #61), from the author's Game Engine Gems 3 chapter: PBD on the strain tensor, anisotropic (done, see [[Strain Based Dynamics]])
* Vertex Block Descent (Chen et al. 2024): graph colouring and per-vertex Newton steps, with collision through the 0.3 contacts (done, see [[Vertex Block Descent]]; in GLSL too, see [[VBD on the GPU]])
* Augmented Vertex Block Descent (Giles et al. 2025; #62): hard constraints by an augmented Lagrangian, an inextensible cloth, hard contacts with Coulomb friction (done, see [[Augmented Vertex Block Descent]]; moved here from 0.5; in GLSL too, see [[AVBD on the GPU]])
* Projective Dynamics (Bouaziz et al. 2014), starting with fast mass-spring (Liu et al. 2013), with a prefactored sparse Cholesky in the core (done, see [[Projective Dynamics]]; the grid's and the beam's matrices are banded, so the core's banded Cholesky factorization does it)
* Efficient Simulation of Inextensible Cloth (Goldenthal et al. 2007): the warp and weft as constraints, enforced by fast projection, a velocity filter of Newton steps with one sparse solve each (done, see [[Efficient Simulation of Inextensible Cloth]]; added before the comparison)
* comparing the solvers (#60): the same scenes for every method, the error a time budget buys on the same springs, stretch against cost, resolution, a stretch plot next to the timing plots in both apps, and the results in the wiki (done, see [[Solver Comparison]])

### 0.5: Robust contact, released 23 December 2026 (see [[Contact Benchmarks]])
* standard benchmark scenes (#64): drape on a sphere, cloth on a rotating sphere, twisted cloth, cloth through a funnel, layers on a rotating sphere, for every method, in the core, the app and the browser; the "before" numbers for the rest of 0.5 (done, see [[Contact Benchmarks]])
* rigid impact zones as the fail-safe for CCD (#36) (done, see [[Collision]])
* predictive contacts (#34): the obstacles' contacts and the close pairs found after the prediction and kept inside PBD's, XPBD's and SBD's iterations (done, see [[Collision]])
* untangling an already tangled cloth (#37; Baraff, Witkin and Kass 2003) (done, see [[Collision]])
* the force-based methods' self-collision on the velocities (Bridson et al. 2002), the close pairs gathered again every few substeps, so that a tightening twist stays clean (done)
* the collision pass, the contact scenes and IPC in the browser (done)
* friction for cloth–object and cloth–cloth contact (#38): Coulomb position friction came in 0.3; the ground of every method and the force-based methods' cloth–cloth contact have it since the collision pass. PBD's cloth slid off the benchmark's spinning sphere not for want of friction but because of its velocity damping (the 0.1 demo's 0.98 a frame), which the contact scenes now leave out (done: 939° of the sphere's 1031°, as XPBD's). The position-based methods' layers on the spinning sphere slid off it as their friction counted no weight from the layers above; their friction now goes with the whole push of the constraints (done: XPBD, SBD, PD, ESIC 729° to 987°; PBD 239° to 743° with its iterations)
* intersection-free contact methods (#66): incremental potential contact (Li et al. 2020) and its codimensional form for cloth and shells (C-IPC, Li et al. 2021) (done, see [[Incremental Potential Contact]]: lagged friction, spinning spheres, ellipsoids and meshes, the cloth's thickness)

### 0.6: Every method on the GPU in GLSL
GLSL first, for the widest reach: OpenGL 3.3 runs on Windows, Linux and macOS, and WebGL2 in every browser, and the GPU methods of 0.3 (PBD, mass-spring Verlet, implicit Euler) already work that way. Fragment shaders only gather: each pixel computes one particle and writes only its own result, with no atomics or shared memory. A method that needs to push its neighbours either has each particle gather what acts on it, or adds its pushes up by drawing them as points with additive blending into a float texture. Every GPU method is checked against a CPU twin on the core, as the 0.3 ones are, on the software renderer, and runs the contact scenes of 0.5.

A feasibility study (23 December 2026) found every method through VBD and AVBD feasible in GLSL, and fast projection (ESIC), incremental potential contact, rigid impact zones and untangling feasible only at high risk: many passes, single precision, and contact sets that change every iteration. Those go to 0.65.

*The building blocks (a spike before the rest; #74)*
* scatter-add by additive blending into float textures, and what to do without `EXT_float_blend` in WebGL2
* a bitonic sort on the GPU, the base of the spatial hash
* signed distance fields in 3D textures, interpolated by hand in WebGL2, against the core's `SdfCollider`

*Collision*
* one GLSL obstacle module for every GPU method: the ground, the ellipsoid, capsules, the spinning sphere (with its surface's velocity), meshes as a signed distance field in a 3D texture; Coulomb friction on the whole push of the iterations, as the CPU methods' since 0.5; the held particles moved every substep (#75)
* `OpenCloth_App --gpu-bench`: a GPU method through a contact scene, read back every frame, with `bench_solvers --part E`'s measures and the GPU timer (#75)
* self-collision: a spatial hash built by a bitonic sort, vertex–triangle and edge–edge proximity gathered per particle (or added up by blending), friction between layers, substeps and a displacement limit in place of full CCD, checked with `CountIntersections` on read-back (#76)

*Solvers (each with a CPU twin)*
* explicit Euler, semi-implicit Euler and IMEX (its fixed filter by conjugate gradients) (#77)
* XPBD (the springs in 12 groups that share no particle, one pass each, the multipliers in textures, a Jacobi option; done, see [[XPBD on the GPU]]) and strain based dynamics (the triangles in 8 groups that share no particle and the bending triples in 6, one pass each, or Jacobi; done, see [[SBD on the GPU]]) (#78)
* Vertex Block Descent and its augmented form: one pass per colour, a 3 x 3 Newton step per particle, the self-collision's contacts as per-particle terms (#79; done, five colours on the grid, see [[VBD on the GPU]] and [[AVBD on the GPU]])
* projective dynamics: the global step by Jacobi with Chebyshev acceleration (Wang 2015; Wang and Yang 2016), in place of the prefactored matrix: one pass an iteration with the local step, rho from a bound (done, see [[Projective Dynamics on the GPU]]) (#80)
* corotated linear FEM for cloth (Rodriguez-Navarro and Susin, VRIPHYS 2006) (#52; done, see [[Corotated FEM on the GPU]])
* meshless FEM and the soft body's tetrahedra: neighbour and element lists in index textures (#81; done: see [[Meshless FEM on the GPU]] and, for the tetrahedra, [[Corotated FEM on the GPU]])
* the meshless cloth (#90; Yuan et al. 2009): a Kirchhoff-Love shell with radial basis shape functions in the cloth's own plane, on the CPU first (done, see [[Meshless Cloth]]), then on the GPU with index lists
* the contact scenes' rows for every GPU method in [[Contact Benchmarks]], with times from a desktop GPU

### 0.65: Every method on GPU compute
Every CPU method and the whole collision pass of 0.5 on compute shaders, which have what fragment shaders lack: scatter writes, atomics and shared memory. One code in WGSL runs natively (through Dawn or wgpu) and in the browser; CUDA covers NVIDIA desktops, with double precision for checking. Each method is checked against its CPU version and its 0.6 GLSL version, and runs the contact scenes.

*WebGPU (WGSL, native and in the browser; #82)*
* the integrators: explicit Euler (midpoint, RK4), semi-implicit Euler, Verlet, implicit Euler (conjugate gradients), IMEX (#84)
* the position-based methods: PBD, XPBD, strain based dynamics, with graph colouring on any mesh (#85)
* the descent methods: Vertex Block Descent, its augmented form, projective dynamics (#86)
* the finite elements: corotated FEM (cloth and tetrahedra) and meshless FEM (#87)
* inextensible cloth by fast projection (ESIC): the constraints' sparse system by preconditioned conjugate gradients (#83)
* incremental potential contact: the barrier's Newton steps, conjugate gradients and the CCD line search (#83)
* the collision pass: a linear BVH (Karras 2012; #40), proximity, CCD with rigid impact zones, predictive contacts, untangling, velocity-level self-collision, friction (#83, #88)

*CUDA and OpenCL*
* every CPU method and the collision pass in CUDA, in double and float, after the WebGPU versions (#41)
* the 0.1 Verlet demo (`OpenCloth_Verlet_CUDA_GLSL_OPENCL_CPU`) on the core: its CUDA and OpenCL halves (the GLSL half is `demos/spring_verlet_glsl`) (#41)
* each checked against the CPU, GLSL and WebGPU results; the [[Contact Benchmarks]] with every GPU version's rows

### 0.7: Materials and stretch control
* nonlinear membrane FEM: StVK, then Neo-Hookean
* Stable Neo-Hookean (Smith, de Goes and Kim 2018) for the soft body's tetrahedra, on the shared energy layer, so that every energy-based solver takes it
* bending models on the shared layer: the dihedral hinge of Discrete Shells (Grinspun et al. 2003) and isometric bending (Bergou et al. 2006)
* strain limiting: continuum strain limiting (Thomaszewski et al. 2009) and multiresolution isotropic strain limiting (Wang et al. 2010), after Provot's edge limiting (1995, in the core since 0.2, see [[Strain Limiting]])
* long range attachments (Kim, Chentanez and Müller 2012): a cheap limit on how far each particle can hang from the pinned ones, for the position-based methods
* measured cloth materials: parameters fitted to real fabrics (Wang, O'Brien and Ramamoorthi 2011; Miguel et al. 2012)
* (the fast projection method for inextensible cloth, Goldenthal et al. 2007, and strain based dynamics, Müller et al. 2014, were planned here and came in 0.45: see [[Efficient Simulation of Inextensible Cloth]] and [[Strain Based Dynamics]])
* BDF2 time integration (Choi and Ko 2002)
* texture mapping and lighting in the app (the 0.1 `ExplicitEuler_TextureMapped_Lit` demo)

### 0.8: Larger and stiffer cloth
* Newton and Newton–Krylov, and L-BFGS (Liu et al. 2017), on the shared energies
* hierarchical position based dynamics (Müller 2008), and smoothed aggregation multigrid for cloth (Tamstorf, Jones and McCormick 2015)
* ADMM projective dynamics (Narain, Overby and Brown 2016; Overby et al. 2017)

### 1.0
* stable core API and documentation
* benchmark results for all methods in the wiki

## Later
* GPU methods on any triangle mesh, not only on a grid (neighbour lists in textures)
* more collision primitives (boxes, convex hulls)
* soft bodies with hexahedral FEM

Not planned for now: adaptive remeshing (ARCSim, Narain, Samii and O'Brien 2012) and adaptive FEM (they change the mesh, and the refitted BVH and the constraints assume it does not change), asynchronous contact mechanics (Harmon et al. 2009), variational integrators beyond those OpenCloth has (Verlet and semi-implicit Euler are variational; Kharevych et al. 2006), shell FEM after Green and Naghdi, yarn-level cloth (Kaldor, James and Marschner 2008; Cirio et al. 2014), and SOCP-based PBD. They may come back once the methods above are in.

_Last modified: 26 December 2026_
