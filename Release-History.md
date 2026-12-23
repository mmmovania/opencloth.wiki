## 0.5 (23 December 2026)

Tag [`v0.5`](https://github.com/mmmovania/opencloth/releases/tag/v0.5).

Robust contact: five benchmark scenes for every CPU method, one collision pass that every CPU method shares, and incremental potential contact, in the core, both [[OpenCloth App]]s and the browser. In the last run no method's cloth passed through itself in any scene, and none blew up. See [[Contact Benchmarks]] and [[Collision]].

* **Contact benchmark scenes** (#64, `opencloth/contact_scenes.h`): a drape on a sphere, a cloth on a spinning sphere, a twisted ribbon, a cloth through a funnel and three layers on the spinning sphere, the same for every CPU method; in both apps' scene menu and `bench_solvers --part E` (`--scene N`, `--skip-scene N`, `--method name`).
* **One collision pass** (`opencloth/collision_pass.h`, `web/app/collision.js`) for every CPU method, in both apps' Collision panel: the obstacles with Coulomb friction, self-collision, and continuous collision detection with **rigid impact zones** as its fail-safe (#36); **predictive contacts** kept inside PBD's, XPBD's and SBD's iterations (#34); **untangling** of a cloth already through itself (#37, after Baraff, Witkin and Kass 2003); and for the force-based methods impulses on the velocities in every substep (after Bridson, Fedkiw and Anderson 2002), the close pairs gathered again every eight substeps. Debug drawing of the close pairs, the zones, the untangling and the BVH.
* **Incremental potential contact** (#66), after Li et al. (2020) and C-IPC (Li et al. 2021): method 14 of both apps; a barrier on every contact, Newton's method with a preconditioned conjugate gradient, a line search that never lets the cloth pass through itself, lagged friction, the cloth's thickness, and spinning spheres, ellipsoids and meshes as obstacles. See [[Incremental Potential Contact]].
* **Friction** (#38): PBD and SBD no longer damp the velocities in the contact scenes (the 0.1 demo's 0.98 a frame slowed the cloth turning with the sphere more than the friction gave back), and the position-based methods' friction goes with the whole push of their constraints and of the layers above, not the depth alone: their stacked layers now wind round the spinning sphere (XPBD, SBD, PD, ESIC 729° to 987° of 1031°; PBD 239° to 743° with its iterations).
* **IMEX** (Desbrun et al. 1999): pinned particles fixed in the filter (it blew up on the twisted ribbon), the springs' damping applied exactly per spring instead of in the filter, and 16 substeps in the contact scenes (its cloth stood in the funnel stiff as a card).
* **PBD** on XPBD's springs in the contact scenes, with its damping per 1/60 s.
* **Tests:** `test_collision_pass`, `test_contact_scenes`, `test_ipc`, and in the browser `test_collision_pass.mjs` and `test_ipc.mjs`; `tools/check.sh` runs the web app's.

## 0.45 (20 December 2026)

Tag [`v0.45`](https://github.com/mmmovania/opencloth/releases/tag/v0.45).

New solvers: six methods from the last twenty years of cloth simulation, each in the core library, in both [[OpenCloth App]]s and in a short demo in `demos/`, with its own tests and wiki page, and every CPU method compared on the same scenes. **The 0.1 demos are no longer in the repository**: every method in them is in the core, the apps and `demos/`, and the demos themselves are in the [`v0.4` tag](https://github.com/mmmovania/opencloth/tree/v0.4/v0.1_demos).

* **XPBD** (#31), after Macklin, Müller and Chentanez (2016) and Macklin et al. (2019, small steps): the mass-spring springs as compliant constraints with their real stiffness, so the cloth stretches as its springs say whatever the iterations; self-collision as PBD's. `demos/xpbd`. See [[XPBD]].
* **Strain based dynamics** (#61), after Müller, Chentanez, Kim and Macklin (2014) and the author's Game Engine Gems 3 chapter: position-based constraints on each triangle's or tetrahedron's strain tensor, so the warp, the weft and the shear each have a stiffness, and area or volume can be kept. `demos/sbd`. See [[Strain Based Dynamics]].
* **Vertex block descent** (#32), after Chen et al. (2024): implicit Euler's step as the minimum of the incremental potential, one particle at a time by a Newton step on its 3 × 3 block, the particles coloured so that each colour is independent. On springs or StVK triangles and tetrahedra, with Rayleigh damping of the relative motion, and contacts as penalty energies with friction. `demos/vbd`. See [[Vertex Block Descent]].
* **Augmented vertex block descent** (#62), after Giles, Diaz and Yuksel (2025): VBD with an augmented Lagrangian: hard springs for an inextensible cloth that still folds, stiffness that ramps up to a stiff spring's own, and hard contacts with the Coulomb friction cone. `demos/avbd`. See [[Augmented Vertex Block Descent]].
* **Projective dynamics** (#33), after Liu et al. (2013) and Bouaziz et al. (2014): a local step that projects each spring to its rest length and each element to its nearest rotation, and a global step with one matrix, factored once; Chebyshev acceleration. A converged step is VBD's to 1e-14 m. `demos/pd`. See [[Projective Dynamics]].
* **Inextensible cloth by fast projection** (#63), after Goldenthal, Harmon, Fattal, Bercovier and Grinspun (2007): the warp and weft edges as constraints, held within 0.1 % by Newton steps of one banded Cholesky solve each, with the paper's halving and a line search for taut rows; the constraint forces under Display. `demos/esic`. See [[Efficient Simulation of Inextensible Cloth]].
* **The solvers compared** (#60): `bench_solvers` runs every CPU method on fixed scenes: the apps' defaults, the same springs against an RK4 reference (error against cost), stretch against cost for the inextensible methods, and cost against resolution; `tools/plot_solver_comparison.py` plots them. The Timing window of both apps has a Stretch tab next to the time per frame. See [[Solver Comparison]].
* **Tests:** `test_stability` gives a sliding cloth still moving at 10 s up to 10 s more to settle, since when a folded, lightly damped cloth slips off the ellipsoid is chaotic (it failed on Windows only by chance).
* **Documentation:** pages for [[Explicit Euler]] and [[Implicit Euler]], which had none; the README's methods name the leapfrog integrator and Provot's strain limiting.

## 0.4 (17 December 2026)

Tag [`v0.4`](https://github.com/mmmovania/opencloth/releases/tag/v0.4).

The 0.1 methods on the core: every method of the 0.1 demos is now in the core library, in both [[OpenCloth App]]s and in a short demo in `demos/`, checked against the 0.1 demo it comes from. **This is the last release with the 0.1 demos** (`v0.1_demos/` and `opencloth_v0.1.sln`): from 0.45 they are removed from the repository and stay available in this tag.

* **Semi-implicit Euler** (#53): the symplectic Euler step, the same steps as Verlet, with its region of stability next to explicit Euler's. `demos/semi_implicit_euler`. See [[Semi-Implicit Euler]].
* **IMEX** (#54), after Desbrun, Schröder and Barr (1999): the forces filtered through M + h²L, factored once by a banded Cholesky factorization, and the rotation the filter adds taken out. `demos/imex`. See [[IMEX Integration]].
* **A shared energy layer** (#55, `opencloth/energy.h`): springs, bending, StVK triangles and tetrahedra, each with energy, gradient, Hessian and constraint form, with references; implicit Euler and PBD use it with unchanged results. See [[Core Library]].
* **Soft bodies** (#56, `opencloth/tet_mesh.h`): tetrahedral meshes with their surface, and a beam of 450 tetrahedra as the "soft body" in both apps, simulated by every CPU method.
* **Corotated FEM** (#57): corotated linear elements for tetrahedra (the 0.1 soft body, with plasticity) and for cloth triangles as membranes, implicit Euler with preconditioned conjugate gradients, and a debug view of the elements (strain, stress, volume change, rotation). `demos/corotated_fem`. See [[Corotated FEM]].
* **Meshless FEM** (#58), after Müller et al. (2004): phyxels, moving least squares deformation gradients and leapfrog steps; within 4 µm of the 0.1 demo with its neighbour lists, the volume force corrected (cof J, where the demo used its transpose), and a debug view of the phyxels. Solids only. `demos/meshless_fem`. See [[Meshless FEM]].
* **Wind** (#59, `opencloth/wind.h`): a pressure drag and skin friction on every triangle from the air's relative velocity, with repeatable gusts, for every CPU method and the soft body, where the 0.1 demo pushed every particle alike. `demos/wind`. See [[Wind]].
* **Visual Studio:** the core, GLFW and Dear ImGui are static libraries of their own in `opencloth.sln`, so the projects no longer list their sources.

## 0.3 (16 December 2026)

Tag [`v0.3`](https://github.com/mmmovania/opencloth/releases/tag/v0.3).

Collision infrastructure: one collision pipeline in the core that every solver shares, self-collision that holds stacks of cloth, meshes and distance fields as obstacles, and three GPU methods in GLSL. See [[Collision]] and the [[Gallery]].

* **Contacts** (#29): one representation for every solver (`opencloth/contact.h`): up to four particles with weights and a normal, so a particle against an obstacle, a vertex against a triangle and an edge against an edge are one type. Every CPU method of the app and the demos takes its ground and ellipsoid through it, with the same results as before. Coulomb friction for position solvers (`ApplyContactPositionFriction`), and capsules.
* **Narrow phase** (#27): vertex–triangle and edge–edge proximity (`opencloth/proximity.h`).
* **Broad phase** (#25, #26): a bounding volume hierarchy built once and refitted every step, and a spatial hash, finding exactly the same pairs (`opencloth/broad_phase.h`); `bench_broad_phase` compares them (the hash wins on open cloth, the BVH once layers fill the hash's cells).
* **Continuous collision detection in the core** (#28), from the 0.1 CCD demo (`opencloth/ccd.h`): the coplanarity cubic with Bernstein rejection, a separating-axis test first, the backups for nearly coplanar motion, in double. `SelfCollision` resolves the contacts in passes and puts back what still crosses (the fail-safe); for PBD, `Gather()` / `ApplyGathered()` keep close pairs apart inside the iterations, with friction between layers, so that stacks settle (in the ten-sheet scene, the particles put back went from 42 000 to none). The ten-layer benchmark went from 131 s to 18 s.
* **No-intersection check** (#48): the stability tests count the edges through a triangle after every step (`CountIntersections`); the methods with self-collision must have none.
* **Self-collision on the core** (#49): "PBD + self-collision" in the app (thickness, passes, BVH or hash, the BVH drawn one level at a time), and `demos/self_collision` (`OpenCloth_Demo_self_collision`) with ten scenes: a falling ribbon, a cloth on a spinning sphere, ten sheets, a cloth on another, a twisting ribbon, a ribbon between two counter-turning cylinders, a cylinder winding up a ribbon sling, the ellipsoid, a table and a torus.
* **Meshes and signed distance fields** (#30, `opencloth/mesh_collider.h`): triangle meshes from OBJ files (or boxes and tori), whose collider also catches a path through a triangle, and distance fields on a grid from a function or a closed mesh. The table and the torus are a "still shape" in both apps, and scenes of the demo.
* **Collision in the web app** (#50): the collision code in JavaScript (`web/app/collision.js`), "PBD + self-collision" and the still shapes in the web app, the demo's scenes on `WebGLOpenClothSelfCollision.html`, and `test_collision.mjs`.
* **Documentation** (#51): the [[Collision]] page, a collision example in `core/README.md`, the [[Gallery]] and a gallery in the README.

* **Position-based cloth on the GPU,** after Simon Green, "Stupid OpenGL Shader Tricks" (NVIDIA, GDC 2003): Jakobsen's Verlet with distance constraints (structural, shear and bending) in GLSL fragment shaders, as the method GPU PBD (GLSL) in both apps and as the C++ demo `OpenCloth_PBD_GLSL(GPGPU)` (`demos/pbd_glsl`); `opencloth::JacobiVerlet` is the same on the CPU, and both stability tests run it. See [[Position-Based Cloth on the GPU]].
* **GPU Mass Spring Verlet,** after the 0.1 demo `OpenCloth_Verlet_GLSL(GPGPU)`: mass-spring forces on the grid and position Verlet, then strain limiting and contact, in fragment shaders. A method of both apps, the C++ demo `OpenCloth_MassSpring_Verlet_GLSL(GPGPU)` (`demos/spring_verlet_glsl`) and the page `web/WebGLOpenClothGPUMassSpring.html`; `opencloth::GridSpringVerlet` is the same on the CPU. See [[Verlet Integration on the GPU]].
* **GPU Implicit Euler,** after J. Rodriguez-Navarro and A. Susin, "Non structured meshes for Cloth GPU simulation using FEM" (VRIPHYS 2006): implicit Euler for the springs in fragment shaders, matrix-free, with their conjugate gradients (one product, one reduction of four dot products and one update an iteration). A method of both apps, the C++ demo `OpenCloth_ImplicitEuler_GLSL(GPGPU)` (`demos/implicit_glsl`) and the page `web/WebGLOpenClothGPUImplicit.html`; `opencloth::GridImplicitEuler` is the same on the CPU. See [[Implicit Euler on the GPU]].
* **Stable steps:** explicit Euler blew up from 37 quads per side with its 48 substeps, as the spring damping per kilogram grows with the grid. Auto substeps (on by default) raise the substeps to the stable step from the springs' largest rates (`opencloth::MaxSpringRates`, `ExplicitStableStep`, `VerletStableStep`), and the Stability tab, now also for explicit Euler, plots each integrator's region of stability with the cloth's stiffest mode. See [[OpenCloth App]].
* **Implicit Euler's derivatives and stability** in both apps: the springs coloured by df/dx or df/dv, heatmaps of both matrices, and the circle test. See [[OpenCloth App]].
* **Precision:** the core computes in double by default, through one number type, `opencloth::Real` (`float` with `-DOPENCLOTH_DOUBLE=OFF`). The 0.1 demos use the core in float and are unchanged; every test runs in both precisions. See [[Core Library]].

## 0.2 (15 December 2026)

Tag [`v0.2`](https://github.com/mmmovania/opencloth/releases/tag/v0.2).

The foundation for the methods to come: the code the demos share moved into a core library without OpenGL, with tests, and the 0.1 demos moved to `v0.1_demos/`. No new physics in the solvers, and the demos behave as before, except where a fix is listed below.

* **The OpenCloth app** (`app/`), see [[OpenCloth App]]: the explicit Euler, Verlet, implicit Euler and PBD methods in one window, with a method selector, parameter sliders, pause, step and reset, mouse dragging, and ImPlot plots of each method's timing. Built with GLFW, Dear ImGui and ImPlot, which are in `dep/`. Each method implements one interface: `Init`, `Step`, `Render`, `DrawUI`, `OnMouse`. The same app runs in the browser ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html)), with the core ported to JavaScript.
* **Demos on the core** ([`demos/`](https://github.com/mmmovania/opencloth/tree/master/demos)): explicit Euler, Verlet, implicit Euler and PBD, each one short `main.cpp` that reads from top to bottom: the scene, the solver step, collisions and the mouse, in a GLFW window with no UI. `demos/common/viewer.h` has the window, camera, drawing and picking.
* **Core library** (`core/`, `opencloth_core`), see [[Core Library]]:
  * the cloth data as a structure of arrays (positions, velocities, masses), with edges, triangles, bending triples, pinned particles and a rectangular-grid generator. Every demo keeps its particles in it, through `v0.1_demos/common/cloth_glm.h`, which shows the arrays as `glm::vec3`s.
  * the **explicit Euler** (with midpoint and RK4), **Verlet**, **implicit Euler** and **position based dynamics** solvers, ported from the demos and checked against them: the same results to the last bit.
  * **picking** (the particle nearest the mouse, or along the mouse ray), the **mouse spring** and the PBD mouse constraint, the **ground** and **ellipsoid colliders** and **fixed time stepping**, used by every demo.
  * tests run by `ctest`: the cloth data, the colliders, picking and stepping, the solvers against values recorded from the 0.1 demos, and every method run without a window and checked for NaNs, bounded energy and settling; the same for the web app with Node.js. Git hooks in `tools/hooks` run them before every commit.
* **New layout:** the 0.1 demos moved, unchanged, to `v0.1_demos/`, with the helpers in `common/`; the WebGL demos moved to `web/`, and the live WebGL links changed with them. Both Visual Studio solutions are in `visual_studio_project/`: `opencloth.sln` for the app and `demos/`, `opencloth_v0.1.sln` for the 0.1 demos. CMake builds everything.
* **GPU Verlet demos:** strain limiting averages its corrections and keeps the velocity, so the cloth no longer jitters when a pinned corner is moved; switching between CPU and GPU in the GLSL demo keeps the cloth where it is; picking takes the particle nearest the mouse.
* **CUDA project:** finds the installed CUDA version by itself, and the solution loads without CUDA.
* **CCD demo:** scene 4 no longer collides with an ellipsoid it does not show, and scene 5 was removed.
* New demo **OpenCloth_PBD_SelfCollision**: particle-based self-collision with spatial hashing, built on the position based dynamics demo. See [[PBD Self-Collision]], including its limitation: a cloth that has already been pulled through itself stays tangled.
* New demo **OpenCloth_PBD_SelfCollision_CCD**: self-collision by continuous collision detection (vertex–triangle and edge–edge), with a fail-safe, so the cloth cannot pass through itself. See [[PBD Self-Collision with CCD]].
* CUDA demo: switching mode with Space carries the cloth state over, so every mode continues from where the previous one stopped.
* **Fabric weight in gsm:** every cloth demo takes its mass from `FABRIC_GSM` (200 g/m², medium cotton), spread over the particles as lumped masses (edges half, corners a quarter), with air damping per kg. The explicit demos take more substeps, since the light edge particles need smaller steps. See [[Units and Time Stepping]].
* Mouse dragging with a damped spring in every non-PBD demo, and with a mouse line in the PBD demos.
* **CMake build for Windows, Linux and macOS** next to the Visual Studio solution (`cmake -S . -B build`). The demos build with Visual Studio, MinGW, GCC and Clang; `v0.1_demos/common/portable.h` covers the few Windows functions they use. The GLSL shaders now also compile on strict drivers such as Mesa (`#version 130` for `gl_VertexID`, float literals). See [[Building and Running]].
* **CCD demo 1.8–2.8× faster** with a per-substep box test before the narrow phase, and a broad-phase debug view on **D**. See [[PBD Self-Collision with CCD]].
* **CCD demo scenes:** a turning cylinder hanging in a ribbon that twists into a rope, and a soft cloth on a rotating sphere (after Bridson et al. 2002), and a 50 m falling ribbon. The cylinder and sphere have Coulomb friction. See [[PBD Self-Collision with CCD]].
* **WebGL demos on three.js r187:** ES modules loaded from a CDN through an import map, split into `cloth.js` (simulation), `app.js` (scene, fixed time step, mouse dragging, controls panel) and one entry module per page. The cloth is a `PlaneGeometry` whose vertex buffer the simulation writes directly.
* Textured WebGL demo: the texture is loaded with CORS and is now 256×256, so it works when served from raw.githack.com.

## 0.1 (December 2026)

The first tagged release. Every demo was reviewed and corrected. Download it from the [releases page](https://github.com/mmmovania/opencloth/releases).

* **Real units** in all demos: gravity -9.81 m/s² applied as `gravity * mass`, 0.01 kg particles, stiffness in N/m. See [[Units and Time Stepping]].
* **Fixed 1/60 s time stepping** with an accumulator capped at 5 steps, and **substeps** for the explicit integrators.
* **Provot strain limiting** corrected: velocities are updated together with positions, Verlet corrects positions only, and the pinned corners take the full correction. A new GPU version runs in GLSL, CUDA and OpenCL. See [[Strain Limiting]].
* **Per-method fixes**
  * Implicit Euler: matrix-free conjugate gradient solve of the Baraff & Witkin system
  * IMEX: correct filter matrix, predictor and angular momentum corrector (see [[IMEX Integration]])
  * Position based dynamics: corrected triangle bending constraint, including the folded case
  * Co-rotated linear FEM: corrected stiffness warping and plasticity
  * Meshless FEM: corrected integration and retuned material parameters (Young's modulus 1.5·10⁶, density 1000)
  * Wind and WebGL: gravity and wind scaled correctly by mass
* **GPU Verlet demos**
  * fixed time stepping in every mode
  * one set of constants shared by the CPU, GLSL, CUDA and OpenCL backends
  * ellipsoid collision in all five modes of the CUDA demo
  * dragging points in every mode
  * no crash when dragging in GPU mode
* **Build**
  * x64 configurations for every project, with the executables written straight to `bin`
  * shared settings in `opencloth_common.props`
  * the CUDA demo builds with CUDA 11.8: the legacy cutil and oclUtils headers were replaced
  * the separate `OpenCloth_Implicit` project was removed, since `OpenCloth_ImplicitEuler` covers it
* **WebGL:** the integration was fixed (three.js `multiplyScalar` changes the vector in place)

## Earlier

Before moving to GitHub, the project was hosted on Google Code, where an IMEX implementation and the first GPU demos were added. A support group for discussion was set up on ResearchGate.

## Planned

See the [[Roadmap]].

_Last modified: 23 December 2026_
