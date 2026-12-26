Implicit (backward) Euler for the mass-spring cloth, solved entirely in fragment shaders, after J. Rodriguez-Navarro and A. Susin, **"Non structured meshes for Cloth GPU simulation using FEM"** (Workshop on Virtual Reality Interaction and Physical Simulation, VRIPHYS 2006). The paper simulates corotational finite elements with implicit Euler and solves the linear system with conjugate gradients on the GPU. OpenCloth has their GPU solver, sections 4 and 4.1, with the springs of Baraff and Witkin that the [[OpenCloth App]]'s implicit Euler uses, so the two can be compared directly. Their finite elements may follow.

* **In the browser,** on a page of its own: `web/WebGLOpenClothGPUImplicit.html` ([open it live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUImplicit.html)); and as the method **GPU Implicit Euler (GLSL)** of the web app ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=18)). Both use `web/app/gpu_method.js` (three.js render targets, GLSL ES 3.0).
* **In C++:** the demo `demos/implicit_glsl`, the project `OpenCloth_ImplicitEuler_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_ImplicitEuler_GLSL_GPGPU` with CMake); and the method **GPU Implicit Euler (GLSL)** of the C++ app. Both use `demos/common/gpu_implicit.h` (OpenGL 3.3).

`opencloth::GridImplicitEuler` (`core/include/opencloth/grid_implicit_euler.h`, and `GridImplicitEuler` in `web/app/core.js`) computes the same on the CPU, operation for operation. One step of it gives the velocities of the CPU implicit Euler, `opencloth::ImplicitEuler`, to 1e-14 (`core/tests/test_interaction.cpp`).

![GPU Implicit Euler in the browser, the cloth dragged over the ellipsoid](images/gpu-implicit-euler.png)

## The system

Each substep of `h` seconds solves, as the CPU implicit Euler does (the paper's equation 11, in velocities):

`A v' = b`, with `A = M − h ∂f/∂v − h² ∂f/∂x` and `b = M v + h f − h (∂f/∂v) v`.

Every particle has 12 springs, to its structural, shear and bending neighbours on the grid. A spring along `d` with length `l`, rest length `r` and direction `n` contributes the 3×3 blocks `∂f/∂x = −ks (n nᵀ + t (I − n nᵀ))`, with `t = max(0, 1 − r/l)` (only the part along the spring when it is compressed, so that `A` stays positive definite), and `∂f/∂v = kd n nᵀ`. The mouse spring adds its own block to its particle.

`A` is never stored. The paper keeps its stiffness matrix in textures; here every product `A p` is a pass whose fragment shader recomputes the blocks of its particle's 12 springs from the positions and sums `M p_i − Σ (h ∂f/∂v + h² ∂f/∂x)(p_i − p_j)`. On a grid that is cheaper than reading 13 blocks of 9 numbers a particle, and it needs no connectivity texture.

## Conjugate gradients in three passes

The paper rewrites conjugate gradients so that an iteration needs one product and **one** reduction (their equations 14 to 19). With `u = A p`, the four dot products

`d_r = r·r`, `d_g = p·u`, `d_b = r·u`, `d_a = u·u`

give `α = d_r / d_g`, the new residual `r'·r' = d_r − 2α d_b + α² d_a` without another reduction, and `β = r'·r' / d_r`. So an iteration is:

1. **u = A p**, one pass.
2. **The four dot products**, one reduction in two passes (`shaders/linear_algebra/reduce_rows.frag` and `sum_rows.frag`): the first adds up each texel row's products into a column, the second adds up the column into one texel whose RGBA holds the four sums. A pass costs its overhead (about 10 µs on a desktop GPU) more than the sums at these sizes, so two passes beat the paper's log₂ passes of 2×2 texels (`reduce_first.frag`, `reduce.frag`), which cloths above 16384 particles still use.
3. **x, r and p** updated together in one pass into three textures (multiple render targets), with `α` and `β` computed in the fragment shader from that one texel, as the paper does with its two framebuffer objects.

A substep is then: a pass for `b`; `u = A v` and the start `x = v, r = b − u, p = r` (into three textures); the reduction of `r·r` and `b·b`; the iterations, four passes each; a pass for `x' = x + h v'` with the obstacles (`shaders/collision/respond.glsl`: pushed out, the velocity loses its part into the surface and, with "slide" or in the contact scenes, Coulomb's friction of the rest); and 4 Jacobi passes of strain limiting, which change the velocity by the correction / h as Provot's does. With the defaults, 2 substeps of 50 iterations, that is about 400 passes a frame. In the contact scenes it takes 16 substeps of 25 iterations: with the small substeps the residual reaches the tolerance in at most 25 in every scene (measured on the GPU), and the frame took 18 ms instead of 66 ms on an RTX 2080.

**No early stop.** A CPU solver stops when the residual is small enough; on the GPU that would mean reading the residual back every iteration and waiting for the GPU. Instead all the iterations run, and an iteration whose residual is already below `tolerance · |b|` changes nothing (the update pass checks it against `b·b`), so the result is that of the early stop, at the cost of the remaining passes. The CPU version does the same, so the two agree.

**Strain limiting after the colliders, in 4 passes.** With 2 substeps the cloth lands hard on the ellipsoid. Strain limiting before the colliders, or in a single Jacobi pass, left the springs stretched by the landing for a step, and the cloth gained 5 to 9 J in the stability test (of 157 J); four passes after the colliders gain about 1 J, like the Gauss-Seidel sweep of the CPU implicit Euler.

## Checking the GPU against the CPU

`OpenCloth_ImplicitEuler_GLSL_GPGPU --check N`, and `openclothApp.checkGpu(N, 'implicit')` or `openclothGpu.check(N)` in the browser's console, run N steps on the GPU and on the CPU from the same start and print the largest distance between them. The GPU computes in float, the CPU in double:

| steps | C++ | web |
|---|---|---|
| 1 | 1 µm | 0.5 µm |
| 30 | 0.08 mm | 0.05 mm |
| 120 | 3.7 mm (3.5 mm on an RTX 2060) | 1.4 mm |

Later, the slide over the ellipsoid amplifies the rounding: on the CPU alone, moving one particle by 10 µm puts the cloth 1.7 cm elsewhere 300 steps later. Both stability tests run the CPU version: no NaNs, nothing in the ellipsoid, bounded energy, and the cloth settles.

## Compared with the others

| | GPU PBD | GPU Mass Spring Verlet | GPU Implicit Euler |
|---|---|---|---|
| model | distance constraints | springs | springs |
| time integration | Verlet, positions | Verlet | backward Euler |
| passes per 1/60 s (defaults) | about 90 | 48 | about 400 |
| stiffer or finer cloth | more passes | more substeps (auto) | stable; more iterations |

Implicit Euler pays for its stability with the solver: about four times the passes of GPU PBD at the defaults. Its passes, though, do not grow with the springs' stiffness or the grid's fineness the way the explicit substeps do, and the paper measures its FEM version on the GPU at about 9 times the speed of the CPU (171 against 19 frames a second on a 64×64 cloth, 2006 hardware).

The same solver with the paper's own finite elements is [[Corotated FEM on the GPU]].

_Last modified: 26 December 2026_
