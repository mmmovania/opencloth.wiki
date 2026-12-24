The mass-spring cloth of the 0.1 demo `OpenCloth_IMEX` in GLSL fragment shaders: **GPU IMEX** (#77), the implicit-explicit integration of Desbrun, Schröder and Barr [1] (see [[IMEX Integration]] for the method on the CPU). Each step filters the forces through one constant matrix, A = M + h² L, removes the rotation the filter adds, and applies the springs' damping exactly along each spring.

* **In the browser,** on a page of its own, `web/WebGLOpenClothGPUIMEX.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUIMEX.html)), and as the method **GPU IMEX (GLSL)** of the web app ([22](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=22)). It uses `web/app/gpu_method.js` (three.js render targets, GLSL ES 3.0).
* **In C++:** the demo `OpenCloth_IMEX_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_IMEX_GLSL_GPGPU` with CMake), `demos/imex_glsl/main.cpp`, and the same method in the C++ app. It uses `demos/common/gpu_imex.h` (OpenGL 3.3).

The shaders are in `shaders/imex/` and `shaders/linear_algebra/`, written once for both apps. `opencloth::GridImex` (`core/include/opencloth/grid_imex.h`, and `GridImex` in `web/app/core.js`) computes the same on the CPU, operation for operation.

## What changes on the GPU

`opencloth::Imex` factors A once (a banded Cholesky factorisation) and then solves with it every step: a forward and a backward substitution, where each unknown waits for the one before it. A fragment pass computes all its texels at once, so it cannot run a substitution. GPU IMEX keeps A and solves the same system with **conjugate gradients**, as GPU Implicit Euler solves its own [2, 3] (see [[Implicit Euler on the GPU]]): A is never stored, and each product A w is one pass that sums a particle's 12 springs. Two more steps of the CPU method run one spring after another (the exact damping) or over the whole cloth (the corrector's sums); the GPU runs them as passes over groups of springs and as reductions. Everything else is the CPU method's.

## Data layout

As for the other GPU methods with velocities, the positions and the velocities are two textures of one render target, one texel a particle (particle `j · columns + i` at texel `(i, j)`), ping-pong between two such targets; a texture holds whether each particle is pinned (r) and its mass (g). GPU IMEX adds: the forces f and (m x, m); the product u = A w; the conjugate gradients' y, r and p, twice; the corrector's per-particle moments (three textures); and 1 × 1 textures for the sums, a 2 × 1 texture for the rotation.

## A substep

```
1. forces.frag      f = m (g + damping v) + Σ springs −ks (l − rest) d/l + the mouse spring     (kd 0: the damping is step 2)
                    and (m x, m) for the centre of mass                                         0 for a pinned particle
2. damping.frag     12 passes: per spring, v_rel along it  ×  exp(−kd h (1/m_a + 1/m_b))       velocities only
3. A y = f          multiply.frag  u = m w + h² Σ ks (w − w_j)                                  conjugate gradients from the
                    + cg_start, the reductions, cg_update (linear_algebra/)                    last substep's y
4. corrector        x_g = Σ m x / Σ m  (a reduction)
                    moments.frag  r × h (m y − f),  m (r·r I − r rᵀ)  (three reductions)        r = x − x_g, free particles
                    rotation.frag  w = I⁻¹ dL  (one fragment)
5. integrate.frag   v' = v + h y − w × (x − x_g),  x' = x + h v'                               then the obstacles
6. strain limiting  implicit_euler/strain_limit.frag
```

**1. The forces** are the shared `mass_spring/forces.glsl` of the other mass-spring methods, with the springs' kd set to 0 when the damping is applied exactly ("implicit damping", on by default; off, kd stays in f, explicit, as in the 0.1 demo).

**2. The springs' damping.** `opencloth::Imex` takes each spring in turn and lets the two ends' relative velocity along it decay by exp(−kd h (w_a + w_b)), shared in proportion to the inverse masses. That change keeps momentum and angular momentum and cannot add energy, so it is stable for any kd, step and mass. Done for all springs at once, as a Jacobi pass would, each particle would get the sum of up to 12 such changes and could overshoot. So the springs are split into **12 groups that share no particle**: the grid's springs run in 6 directions, (1,0), (0,1), (1,1), (1,−1) (structural and shear) and (2,0), (0,2) (bending), and each direction splits in two by the parity of the column or row where a spring starts (of half the column or row for the bending springs, which span two). Within a group every particle has at most one spring, so one pass applies the whole group exactly (`damping.frag`: a particle finds whether it starts or ends a spring of the group, and applies its end's share). The 12 passes are the CPU's sweep with the springs in another order.

**3. The filter.** A = M + h² L with L the springs' ks-weighted Laplacian, treating every spring as if its rest length were zero, so A never changes. A pinned particle's row is cut off from the system: its y stays 0, and its springs hold its free neighbours in full (in their diagonal), as `opencloth::Imex`'s filter has them. The conjugate gradients are GPU Implicit Euler's passes (`cg_start.frag`, `cg_update.frag`, the reductions), all iterations always run (nothing is read back), and an iteration changes nothing once |r| ≤ tolerance |f|. They start from the last substep's solution, which changes little from one substep to the next. The reductions are now shared (`demos/common/gpu_reduce.h`, and `makeReduction`/`reduceTo` in the web app), with a third mode that sums a texture's texels.

**4. The corrector.** The filter adds angular momentum the forces never had; the corrector measures it about the centre of mass, dL = Σ (x − x_g) × h (f' − f) with the filtered forces f' = m y, and removes it as a rigid rotation w = I⁻¹ dL, I the free particles' inertia tensor. On the GPU these are reductions: one for x_g (from the forces pass's second output), then one each for dL, the inertia's diagonal and the rest of it (`moments.frag` writes each particle's part in three textures), and one fragment inverts the 3 × 3 tensor (`rotation.frag`; w is 0 if it is singular). As in the CPU method, the corrector is on in the 0.1 scene and off in the contact scenes, where the cloth is held or lies on obstacles and its angular momentum is not conserved.

**5. Integration** applies v += h y and the rotation, moves the particles, and then the obstacles, the pinned, dragged and held particles, exactly as the other GPU methods with velocities (`collision/respond.glsl`).

## Passes

With the defaults (8 substeps in the 0.1 scene, 20 conjugate gradient iterations, implicit damping and the corrector on), a substep is 1 forces pass, 12 damping passes, 2 passes to start the conjugate gradients and a reduction of 2, 4 a conjugate gradient iteration (A p, a reduction of two passes, the update), 8 reduction passes, the moments and the rotation for the corrector, 1 integration pass and 1 of strain limiting: about 109 passes, 870 a 1/60 s step (16 substeps in the contact scenes, without the corrector: about 1,600). The iterations are most of it; fewer reach the tolerance on many scenes, since each starts from the last solution.

## Checking the GPU against the CPU

`OpenCloth_IMEX_GLSL_GPGPU --check N`, and `openclothApp.checkGpu(N, 'imex')` in the browser's console (`openclothGpu.check(N)` on the GPU page), run N steps on the GPU and on `GridImex` from the same start and print the largest distance between them. The GPU computes in float, the CPU in double. `GridImex` differs from the CPU method `opencloth::Imex` only in solving the filter by conjugate gradients instead of exactly, and in the springs' order in the damping sweep.

## Compared with the others

| | GPU Explicit Euler | GPU IMEX | GPU Implicit Euler |
|---|---|---|---|
| time integration | forward Euler | implicit-explicit: the linear part of the springs implicit, the rest explicit | backward Euler |
| linear system | none | A = M + h² L, constant | A = M − h df/dv − h² df/dx, every step |
| solver on the GPU | none | conjugate gradients, from the last solution | conjugate gradients, from the velocities |
| damping | in the forces | exact per spring, 12 passes | implicit |
| passes per 1/60 s (defaults) | about 96 | about 870 | about 400 |

## References

1. M. Desbrun, P. Schröder and A. Barr, **"Interactive Animation of Structured Deformable Objects"**, *Graphics Interface '99*, pp. 1–8 ([PDF](http://graphicsinterface.org/wp-content/uploads/gi1999-1.pdf)): the filter M + h² L, its predictor and the angular momentum corrector.
2. J. Bolz, I. Farmer, E. Grinspun and P. Schröder, **"Sparse Matrix Solvers on the GPU: Conjugate Gradients and Multigrid"**, *ACM Transactions on Graphics* 22(3) (SIGGRAPH 2003), pp. 917–924 ([doi:10.1145/882262.882364](https://doi.org/10.1145/882262.882364)): conjugate gradients in fragment shaders, with reductions for the dot products.
3. J. Rodriguez-Navarro and A. Susin, **"Non structured meshes for Cloth GPU simulation using FEM"**, *VRIPHYS 2006*: the GPU conjugate gradients GPU Implicit Euler follows, with the four dot products of an iteration in one reduction.
4. D. Baraff and A. Witkin, **"Large Steps in Cloth Simulation"**, SIGGRAPH 1998: the implicit step IMEX approximates ([[Implicit Euler]]).
5. X. Provot, **"Deformation Constraints in a Mass-Spring Model to Describe Rigid Cloth Behavior"**, *Graphics Interface '95*, pp. 147–154 ([doi:10.20380/GI1995.17](https://doi.org/10.20380/GI1995.17)): the strain limiting.

_Last modified: 24 December 2026_
