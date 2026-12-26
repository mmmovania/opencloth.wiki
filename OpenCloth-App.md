The OpenCloth app (`app/`) shows the methods of the [[Core Library]] in one window: choose a method, change its parameters while it runs, pause, step or reset it, pull the cloth with the mouse, and compare how long each method takes. It is built with GLFW, Dear ImGui, ImPlot and OpenGL 3.3, all included in `dep/`.

![The OpenCloth app: explicit Euler, with a particle pulled by the mouse spring](images/opencloth-app.png)

## Methods

Each method runs the 0.1 demos' scene (a 4 m cloth held at two corners above an ellipsoid) with that demo's default parameters. By default two things differ: the cloth slides over the ellipsoid and keeps a small margin from it (see below), and implicit Euler takes 2 substeps a frame instead of 1, since with 1 the falling cloth lands deep in the ellipsoid and gains energy when it is pushed out (the stability test found this). With the contact set to "stop", the margin to 0 and implicit Euler's substeps to 1, the positions match the 0.1 demos to the last bit.

| Method | Solver | Defaults |
|---|---|---|
| Explicit Euler | explicit Euler, midpoint or RK4, Provot strain limiting; see [[Explicit Euler]] | 48 substeps (more if the cloth needs them, see *Stable steps*), ks 500/500/600 N/m, kd -1, air drag -1.25 /s |
| Semi-implicit Euler | semi-implicit (symplectic) Euler, Provot strain limiting; the same steps as Verlet, see [[Semi-Implicit Euler]] | 24 substeps (more if needed), kd -0.25, air drag -1.25 /s |
| Verlet | position Verlet, positions-only strain limiting | 24 substeps, kd -0.25, air drag -1.25 /s |
| Implicit Euler | backward Euler (Baraff and Witkin), conjugate gradients; see [[Implicit Euler]] | 2 substeps per 1/60 s (the demo: 1), 16 in the contact scenes, kd -2, no air drag |
| IMEX | implicit-explicit (Desbrun, Schröder and Barr 1999): the forces filtered through M + h²·L, factored once, pinned particles fixed in it, the springs' damping applied exactly along each spring ("implicit damping", on; off: explicit, the 0.1 demo), then the rotation the filter added removed (a switch, off in the contact scenes); fast, less accurate under large deformation; see [[IMEX Integration]] | 8 substeps (16 in the contact scenes), kd -2, air drag -1.25 /s |
| Corotated FEM | corotated linear finite elements: the soft body's tetrahedra as an elastic (optionally plastic) solid, or the cloth's triangles as membranes with bending springs; stiffness warping as a switch; see [[Corotated FEM]] | soft body: 1 step, 30 kPa; cloth: 4 substeps (16 in the contact scenes), 1000 N/m |
| Meshless FEM | meshless finite elements (Müller et al. 2004): the soft body's particles as phyxels, each one's deformation fitted to its ten nearest neighbours by moving least squares; leapfrog steps. Solids only; see [[Meshless FEM]] | 16 substeps, 30 kPa, 10 neighbours |
| PBD | position based dynamics: distance and triangle bending constraints, or XPBD's springs as distance constraints as stiff as XPBD's (the contact scenes' default); the damping per 1/60 s | 10 iterations, stretch 1, bending 0.5; ten substeps and XPBD's springs in the contact scenes |
| XPBD | extended position based dynamics (Macklin et al. 2016): the springs as constraints with their real stiffness (compliance 1/ks) and Lagrange multipliers, small steps; PBD's triangle bending as an option; see [[XPBD]] | 10 substeps of 2 iterations, ks 500/500/600 N/m |
| SBD | strain based dynamics (Müller et al. 2014; Game Engine Gems 3): PBD on each element's strain tensor, the stretch along the warp and the weft, the shear and the area (or a tetrahedron's three stretches, three shears and volume), each with its own stiffness; see [[Strain Based Dynamics]] | 10 iterations, every mode 1, area 0, bending 0.5; ten substeps in the contact scenes |
| VBD | vertex block descent (Chen et al. 2024): implicit Euler's step as the minimum of the incremental potential, one particle at a time by a Newton step on its 3 × 3 block, the particles coloured to be independent; the springs or StVK triangles (tetrahedra for the soft body), Chebyshev acceleration, contacts as penalty energies with friction, self-collision as an option; see [[Vertex Block Descent]] | 10 substeps of 2 iterations, ks 500/500/600 N/m |
| AVBD | augmented vertex block descent (Giles et al. 2025): VBD with an augmented Lagrangian; the structural and shear springs hard (an inextensible cloth), the bending springs ramped, the contacts hard with the friction cone; see [[Augmented Vertex Block Descent]] | 20 substeps of 2 iterations, inextensible |
| PD | projective dynamics (Liu et al. 2013, Bouaziz et al. 2014): implicit Euler's step by local projections (each spring to its rest length, each element to its nearest rotation) and a global solve with one matrix, factored once; the springs or strain constraints with the bending springs; contacts and self-collision as XPBD's; see [[Projective Dynamics]] | 10 substeps of 2 iterations, ks 500/500/600 N/m |
| ESIC | efficient simulation of inextensible cloth (Goldenthal et al. 2007): the warp and weft edges as constraints, kept within the permissible strain by fast projection (Newton steps of one sparse solve), shear and bending springs implicit or explicit, contacts and self-collision last; the constraint forces under Display; the cloth only; see [[Efficient Simulation of Inextensible Cloth]] | 10 substeps, permissible strain 0.1 %, shear 500 and bending 600 N/m, implicit |
| IPC | incremental potential contact (Li et al. 2020; C-IPC, Li et al. 2021): implicit Euler's step as the minimum of the incremental potential with a barrier on every contact, by Newton's method and a line search that never lets the cloth pass through itself; lagged friction, the cloth's thickness; its contacts are its own (no collision pass); see [[Incremental Potential Contact]] | 2 substeps, d̂ 1 cm, κ from the masses, ks 500/500/600 N/m |
| Meshless Cloth | a meshless Kirchhoff-Love thin shell (Yuan et al. 2009): radial basis shape functions with a quadratic polynomial in the cloth's (u, v) plane, membrane and bending from one continuum integrated over each particle's cell, each cell corotated by its particle's rotation (Higham's iteration); implicit Euler with block-Jacobi PCG: see [[Meshless Cloth]] | E t 1000 N/m, ν 0.3, 1 mm thick, 2 substeps (16 in a contact scene) |
| GPU PBD (GLSL) | Jakobsen's position-based Verlet in GLSL fragment shaders, after Simon Green (GDC 2003): see [[Position-Based Cloth on the GPU]] | 4 substeps of 20 Jacobi passes, relaxation 1.5, damping 0.99 |
| GPU Implicit Euler (GLSL) | backward Euler for the springs, conjugate gradients in fragment shaders after Rodriguez-Navarro and Susin (VRIPHYS 2006): see [[Implicit Euler on the GPU]] | as implicit Euler: 2 substeps of 50 iterations, kd -2 |
| GPU Explicit Euler (GLSL), GPU Semi-implicit Euler (GLSL) | the mass-spring cloth with explicit or semi-implicit Euler in fragment shaders, one pass a substep and strain limiting: see [[Explicit Euler on the GPU]] | as explicit Euler (48 substeps, kd -1) or semi-implicit Euler (24 substeps, kd -0.25), auto substeps |
| GPU Midpoint (GLSL), GPU RK4 (GLSL) | the explicit Euler method's midpoint and RK4 in fragment shaders, one pass a stage into the next state and the running sum: see [[Explicit Euler on the GPU]] | as explicit Euler: 48 substeps, kd -1, auto substeps |
| GPU IMEX (GLSL) | IMEX in fragment shaders: the filter M + h²·L by conjugate gradients, the springs' damping exactly in 12 passes of springs that share no particle, the corrector from reductions: see [[IMEX on the GPU]] | as IMEX: 8 substeps (16 in the contact scenes), kd -2, 20 CG iterations |
| GPU XPBD (GLSL) | XPBD in fragment shaders: the grid's springs as constraints with compliance 1/ks, their multipliers in textures, 12 groups of springs that share no particle a pass each (or Jacobi, under-relaxed); GPU PBD's self-collision and friction: see [[XPBD on the GPU]] | as XPBD: 10 substeps of 2 iterations, ks 500/500/600 N/m, kd -0.25 |
| GPU SBD (GLSL) | SBD in fragment shaders: each triangle's stretch along the warp and the weft, shear and area, 8 groups of triangles that share no particle a pass each and PBD's bending in 6 groups of triples (or Jacobi, the corrections averaged); GPU PBD's self-collision and friction: see [[SBD on the GPU]] | as SBD: one step of 10 iterations (10 substeps in the contact scenes), stretch 1, 1, shear 1, area 0, bending 0.5 a step |
| GPU PD (GLSL) | PD in fragment shaders: each iteration one pass that does the local projections (the springs, or each triangle's strain with the bending springs) and one Jacobi sweep of the global step, then Chebyshev's blend (rho a bound on the sweep's by default); GPU PBD's self-collision and friction: see [[Projective Dynamics on the GPU]] | 10 substeps of 10 iterations, the springs 500/500/600 N/m |
| GPU VBD (GLSL) | VBD in fragment shaders: y, each particle's contact at y, then each iteration five passes, one a colour ((i + 2j) mod 5), each particle of the colour a Newton step on its 3 × 3 block (the springs, or StVK triangles with the bending springs, the mouse, a penalty contact with friction); GPU PBD's self-collision: see [[VBD on the GPU]] | as VBD: 10 substeps of 2 iterations, the springs 500/500/600 N/m, kd -0.25 |
| GPU AVBD (GLSL) | AVBD in fragment shaders: GPU VBD's passes with the structural and shear springs hard, the bending springs ramped, the contacts hard with the friction cone; each constraint's penalty and multiplier in textures, warm started once a substep and updated after each iteration by passes of their own: see [[AVBD on the GPU]] | as AVBD: 20 substeps of 2 iterations |
| GPU Corotated FEM (GLSL) | Corotated FEM in fragment shaders on GPU Implicit Euler's solver. Cloth: each triangle's rotation once a step, the membranes gathered by each particle from its 6 triangles in b and in every product A w, the bending springs. Soft body: each tetrahedron's rotation, each particle gathering its tetrahedra from an index texture. Plain conjugate gradients: see [[Corotated FEM on the GPU]] | as Corotated FEM: the cloth 4 substeps of 50 iterations, the soft body one step of 50 |
| GPU Meshless FEM (GLSL) | Meshless FEM in fragment shaders on the soft body: each phyxel's F from its neighbours' index list, each particle's force gathered from its holders' list; leapfrog: see [[Meshless FEM on the GPU]] | as Meshless FEM: 16 substeps |
| GPU Mass Spring Verlet (GLSL) | mass-spring forces and position Verlet in GLSL fragment shaders, after the 0.1 demo `OpenCloth_Verlet_GLSL(GPGPU)`: see [[Verlet Integration on the GPU]] | as Verlet: 24 substeps (more if needed), kd -0.25, air drag -1.25 /s |

The three GPU methods simulate the cloth in float textures and draw it straight from them; the positions come back to the CPU only to pick a particle. Their panels show the GPU time per step.

## Using it

* **Method**: the selector at the top. Switching restarts the simulation.
* **Pause, Step, Reset**: buttons, or Space, S (when paused) and R.
* **Scene**: quads per side and fabric weight (both restart the simulation), and the ellipsoid on or off. All methods share the scene, so they can be compared.
  * **scene** (since 0.5): the 0.1 demos' scene, or one of the five contact benchmark scenes (#64): drape on a sphere, cloth on a rotating sphere, twisted cloth, cloth through a funnel and layers on a rotating sphere, each with its own obstacles, friction and camera, and a softer cloth (every method's bending ×0.001, shear ×0.01; the sliders keep their values); scene 5's three layers are drawn red, blue and yellow. Entering one turns on self-collision and CCD; the GPU methods and Meshless FEM run the 0.1 scene only. `--scene N` / `?scene=N` starts with scene N; the self-collision page also has them, as scenes 11 to 15, stepped by its PBD. See [[Contact Benchmarks]].
  * **body** (since 0.4): the cloth, or a **soft body**, a beam of 10 × 3 × 3 cubes of 20 cm cut into 450 tetrahedra, held at one end over the ellipsoid, with its density (15 kg/m³ by default, about expanded polystyrene). The mass-spring methods put springs on the tetrahedra's edges and PBD distance constraints, so the beam sags and wobbles as a spring network does. "Corotated FEM" simulates it as an elastic solid (see [[Corotated FEM]]), "Meshless FEM" as a cloud of phyxels (see [[Meshless FEM]]). The GPU methods simulate the cloth only, Meshless FEM the soft body only. `--body 1` in the C++ app, `?body=1` in the web app.

    ![A soft body of tetrahedra sagging onto the ellipsoid, implicit Euler with springs on its edges](images/soft-body.jpg)
  * **Ellipsoid contact**: "slide" (the default) removes the part of a particle's velocity that goes into the ellipsoid and reduces the part along it by the **contact friction** (0.2). "Stop" sets the whole velocity to zero, as the 0.1 demos do; with 48 substeps a frame, that glues the explicit Euler cloth to the ellipsoid.
  * **Collision margin**: the particles keep this fraction of the radius (0.05) off the ellipsoid. Only the particles collide, so without a margin the triangles between them cut into the ellipsoid.
* **Collision** (since 0.5): **self-collision** and **CCD** for every CPU method on the cloth but IPC, whose barrier keeps its contacts, one collision pass any integrator can use ([[Collision]]): the cloth's layers kept the thickness apart with Coulomb friction between them, and its motion checked continuously so that it never passes through itself; the thickness, the friction between layers, the push iterations, the resolve passes, **impact zones** (rigid impact zones before the fail-safe, #36), **predictive** contacts (#34: PBD, XPBD and SBD keep the obstacles' contacts and the close pairs inside their iterations), **untangle** (#37: a cloth already through itself moved back, step after step), the broad phase (a refitted BVH or a spatial hash) and, for the force-based methods, **gather every** (substeps; the close pairs gathered again every 8 substeps, at least eight times a frame). The position-based methods run it every substep; the force-based ones stop close pairs with impulses on their velocities in every substep and check the motion once a step. Both are off in the 0.1 scene and on in the contact scenes; `--collision` turns them on. **Show**: the close pairs (yellow lines between their closest points), each rigid impact zone in its colour, the untangling (the cut edges red, the regions that went through orange, the particles moved back white; held a second) and one level of the BVH. It replaces "PBD + self-collision" (now PBD with the boxes ticked); the methods are numbered the same in both apps: 0 explicit Euler to 13 ESIC, 14 IPC, 15 to 17 the GPU methods.
* **Wind** (since 0.4): shared by the methods, without restarting them: speed, direction, gusts, the drag coefficients and an arrow for the air's velocity. Every CPU method takes it, for the cloth and the soft body; the GPU methods have none yet. `--wind S` / `?wind=S` start with it on. See [[Wind]].
* **Display**: the cloth's surface, its edges and its particles; for VBD, **Vertex colours (VBD)**: each particle's share of the surface in its colour.
* **Solver**: the method's own parameters (substeps, stiffness, damping, iterations, the integrator, strain limiting, the mouse spring), applied while it runs.
* **Timing**, two tabs. **Time**: a plot of the simulation time of each frame for the current method, and a horizontal bar per method with its mean time per 1/60 s step, for every method that has run. **Stretch**: the same for the largest stretch of a warp or weft edge after each frame, (length − rest) / rest, so what a method costs and how far it lets the cloth stretch sit side by side (the GPU methods keep their particles on the GPU and show none). Switch between methods to compare them, or start the C++ app with `--compare N`, which runs each for N frames. For measured comparisons on fixed scenes see [[Solver Comparison]].
* **Implicit Euler: derivatives and stability.** Under **Derivatives** in its solver settings, in both the C++ and the web app:
  * **Color springs by** df/dx or df/dv: each spring in the colour of the size (Frobenius norm) of its 3×3 block in the solver's matrix, over a grey surface, with a colour scale. The auto range spans the 5th to 95th percentile, so a few springs pulled hard at a pinned corner do not squeeze the colours of the rest. df/dx = −ks (n nᵀ + (1 − L/l)(I − n nᵀ)) grows as a spring stretches; for a compressed spring the solver keeps only its part along the spring. df/dv = kd n nᵀ has the same size |kd| for every spring; only its direction turns.
  * **Plots**, with two tabs. **df/dx and df/dv**: both 3n × 3n matrices as heatmaps, one cell per particle pair; the bright diagonal holds each particle's sum over its springs. **Stability**: the circle test of Witkin and Baraff's SIGGRAPH course notes. On x′ = ω(−y, x) the exact solution goes round a circle; each step multiplies the point by the method's amplification factor R(ihω). Explicit Euler (|R| = √(1 + (hω)²) > 1) spirals out, implicit Euler (|R| = 1/√(1 + (hω)²) < 1) spirals in: stable at any step, but it damps. Midpoint and RK4 are there for comparison. **The cloth's** sets hω to a structural spring of the current cloth over one substep: about 3 radians by default, which is why explicit Euler needs 48 substeps and implicit Euler damps the cloth so much.
* **Explicit Euler: stability.** "plots: stability" opens the same Stability tab for explicit Euler (see *Stable steps*).
* **Mouse**: left drag on the cloth pulls a particle: a damped spring for the force-based methods, a constraint for PBD; a pinned corner follows the mouse directly. Left drag elsewhere turns the camera, right or middle drag moves it, and the wheel zooms.

## Stable steps

An explicit method is stable only while every mode of the cloth, scaled by the step, lies in the method's **region of stability**: the h·λ where one step's amplification factor has |R(hλ)| ≤ 1. For explicit Euler, R = 1 + hλ, so the region is the disk of radius 1 round −1. A spring mode x″ = −d x′ − ω² x has λ² + dλ + ω² = 0.

The damping of the springs, kd, is per spring, while the particles get lighter as the grid gets finer (their mass goes as 1/quads²). The damping rate per kilogram, d, therefore grows as quads², and on a fine cloth its mode is overdamped and real: λ ≈ −d. Stability then needs h·d ≲ 2. With the default 48 substeps (h = 1/2880 s):

| quads per side | d (1/s) | ω (rad/s) | h·\|λ\| | |
|---|---|---|---|---|
| 20 | 1 920 | 1 022 | (complex pair, inside) | stable |
| 36 | 6 222 | 1 840 | 1.95 | stable |
| 37 | 6 572 | 1 891 | 2.07 | blows up within a few steps |

The blow-up starts at the particle next to a pinned corner; contact, strain limiting and air drag play no part. The core finds the largest rates with a power iteration over the springs (`opencloth::MaxSpringRates`, 100 iterations: d within 0.2 %), and `ExplicitStableStep` and `VerletStableStep` turn them into the largest stable step (for Verlet with the velocity (x − x_prev)/h: h²ω² + 2hd ≤ 4). Verlet hits the same wall later: with its 24 substeps it is unstable from about 40 quads per side (at 58 it needs 47). Its strain limiting keeps the cloth from flying apart, so instead of blowing up it crumples and never settles. **Auto substeps**, on by default for explicit Euler, Verlet and GPU Mass Spring Verlet, raises the substeps to that step with a 5 % margin, and the note next to it says from how many substeps the cloth is stable (53 for explicit Euler at 37 quads, 147 at 60).

The **Stability** tab shows it, for explicit and for implicit Euler: next to the circle test, the plane of h·λ with each integrator's region (explicit Euler the disk round −1, implicit Euler everything outside the disk round +1, midpoint and RK4 for comparison), the circle test's point ihω, and the cloth's stiffest mode at the current substep (white squares). Below, explicit Euler at 37 quads with auto substeps off: the left square lies just outside the disk.

![Explicit Euler's Stability tab: 37 quads, 48 substeps, the cloth's stiffest mode just outside the disk](images/stability-regions.png)

The app picks a particle along the ray from the camera through the mouse (`opencloth::PickParticleOnRay`), so it does not need to read the depth buffer as the GLUT demos do.

## How it is built

Every method implements one small interface, `Method` (`app/method.h`):

| Function | |
|---|---|
| `Init()` | builds the scene and the solver; also called by Reset |
| `Step(dt)` | advances the simulation by one fixed step |
| `Render(renderer, camera)` | draws the simulation |
| `DrawUI()` | draws the method's sliders in the app's panel |
| `OnMouse(event)` | picking and dragging, from the mouse ray |

The app owns the window, the camera, the panels, the fixed time step and the timing. The cloth methods derive from `ClothMethod`, which provides the scene, drawing and the mouse, so a method file holds little more than its step, a few calls into the core:

```cpp
for (int s = 0; s < substeps_; s++) {
    opencloth::ComputeForces(p, springs_, forces_, mouse, f_);
    opencloth::IntegrateExplicitEuler(p, f_, h);
    CollideScene(p.x.data(), p.y.data(), p.z.data(),
                 [&](std::size_t i) { p.vx[i] = p.vy[i] = p.vz[i] = 0; });
    opencloth::LimitStrain(p, springs_, h, max_stretch_);
}
```

Adding a method takes a class in `app/methods/`, a line in `MakeMethods()` in `app/main.cpp`, and the file in `CMakeLists.txt` and `OpenCloth_App.vcxproj`. See [`app/README.md`](https://github.com/mmmovania/opencloth/blob/master/app/README.md).

## In the browser

The same app runs in WebGL: [open it live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html), nothing to install. It is `web/WebGLOpenClothApp.html`, with

* `app/core.js`: the core library ported to JavaScript (the grid, forces, the integrators, implicit Euler with conjugate gradients, strain limiting, PBD, the colliders, picking along the mouse ray and fixed time stepping),
* `app/methods.js`: the same four methods with the same defaults and the same interface (`init`, `step`, `render`, `drawUI`, `onMouse`),
* `app/main.js`: three.js for drawing, lil-gui for the panel, and the timing plots on a canvas,
* `app/gpu_method.js`: the two GPU methods, **GPU PBD (GLSL)** (see [[Position-Based Cloth on the GPU]]) and **GPU Mass Spring Verlet (GLSL)** (see [[Verlet Integration on the GPU]]), simulated and drawn on the GPU. Their panels show the GPU time per step where the browser reports it; `openclothApp.checkGpu(300)` and `openclothApp.checkGpu(120, 'springs')` in the console compare them with their CPU versions.

It has everything the C++ app has: the method selector, the sliders, pause, step and reset (Space, S, R), mouse dragging, the camera controls and both timing plots. It has the same contact options, and since 0.5 the contact scenes (`app/contact_scenes.js`), the Collision panel with its debug drawing (`app/collision.js`: the collision pass, impact zones, predictive contacts, untangling) and IPC (`app/ipc.js`), with the same numbers in their tests (`test_collision_pass.mjs`, `test_ipc.mjs`). One difference: in the 0.1 scene with the Collision panel off, its position-based methods keep their own contacts, where the C++ app's go through the collision pass. With "stop" and margin 0, after one second of simulation its positions are within 0.22 mm of the 0.1 demos', the difference between JavaScript's double and the C++ core's float arithmetic. `?method=N` in the address starts it with method N.

## Building and running

* **Visual Studio:** build the `OpenCloth_App` project of `visual_studio_project\opencloth.sln` as Release | x64. It is written to `bin\` with the other demos.
* **CMake:** built with everything else; run `build/bin/OpenCloth_App`. GLFW is built from `dep/glfw` unless GLFW 3.3 or later is installed. On Linux that needs the X11 development headers: `sudo apt install libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev`. `-DOPENCLOTH_APP=OFF` leaves the app out.
* **Without a screen:** `--method N` starts with method N, `--frames N` quits after N frames (stepping exactly 1/60 s each), and `--screenshot file.ppm` saves the last frame. Under Linux, `xvfb-run` provides a virtual display.

_Last modified: 26 December 2026_
