Strain based dynamics on the grid's triangles in GLSL fragment shaders: **GPU SBD** (#78). SBD [1] constrains the entries of each triangle's strain tensor in directions of the material's own, rather than the lengths of its edges: stretch along the warp, stretch along the weft and the shear between them, each with its own stiffness, so a cloth can stretch more one way than the other (see [[Strain Based Dynamics]] for the method on the CPU, which follows [1] and the author's Game Engine Gems 3 chapter [2]).

* **In the browser,** on a page of its own, `web/WebGLOpenClothGPUSBD.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUSBD.html)), and as the method **GPU SBD (GLSL)** of the web app ([25](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=25)). It uses `web/app/gpu_method.js` (three.js render targets, GLSL ES 3.0).
* **In C++:** the demo `OpenCloth_SBD_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_SBD_GLSL_GPGPU` with CMake), `demos/sbd_glsl/main.cpp`, and the same method in the C++ app. It uses `demos/common/gpu_sbd.h` (OpenGL 3.3).

The shaders are in `shaders/sbd/`, written once for both apps; the prediction and the friction are GPU PBD's (`shaders/pbd/`). `opencloth::GridSbd` (`core/include/opencloth/grid_sbd.h`, and `GridSbd` in `web/app/core.js`) computes the same on the CPU, operation for operation.

## What changes on the GPU

`opencloth::SbdSolver` projects one triangle after another: its stretch along the warp, then along the weft, then its shear, then (if on) its area, each projection seeing the ones before; then PBD's bending on each triple, one after another. A fragment pass computes every texel at once from the textures as they were when the pass began, and a fragment writes only its own particle. Two ways around that, as for GPU XPBD (see [[XPBD on the GPU]]):

* **Groups that share no particle (Gauss-Seidel, the default).** The cloth's quads are split along alternating diagonals (MakeGrid's triangles). Two quads whose first corners have the same column parity and the same row parity share no particle, and neither do their first triangles, nor their second ones. So the triangles fall into **8 groups**: the 4 parities of a quad's first corner, times which of its 2 triangles. The bending triples (three particles in a row or a column, PBD's triangle bending keeping the middle one at its rest distance from their centre [3]) fall into **6**: along the columns or along the rows, times the start's coordinate mod 3. In each group a particle belongs to at most one element, so one pass solves the group exactly as solving its elements one after another would. 14 passes are one iteration, the CPU's sweep in another order. A particle finds its triangle in a group with `shaders/common/triangles.glsl` (`opencloth/grid_triangles.h` on the CPU), which GPU PD shares (see [[Projective Dynamics on the GPU]]).
* **Every constraint at once (Jacobi).** One pass an iteration (`jacobi.frag`): each of the particle's triangles (up to 6) and triples (up to 6) projected from the positions at the iteration's start, and the particle moved by the mean of its corrections times a relaxation (1 by default), the averaging of Macklin et al. [4]. Fewer passes, but more iterations for the same stiffness.

## An element in each of its fragments

A triangle's constraints change all three of its corners, and each corner is a fragment. Each one reads the same texels, the three positions, their inverse masses and the triangle's Q⁻¹, and runs the same projections in the same order (`project_triangle` in `strain.glsl`, the operations of `SbdSolver::ProjectElement`); each keeps its own corner. A triple's bending is done the same way (`bend`). No fragment writes another's texel. Per triangle, with Q⁻¹ = [c₀ c₁] and F = [f_u f_v] = [p₁ − p₀, p₂ − p₀] Q⁻¹:

```
stretch u   C = |f_u| − 1                     (or S_uu − 1 = |f_u|² − 1)
stretch v   C = |f_v| − 1                     (or S_vv − 1)
shear       C = f_u·f_v / (|f_u| |f_v|)       (or S_uv = f_u·f_v)
area        C = |f_u × f_v| − 1               (off by default)
each        Δp_k = −k C w_k ∇_k C / Σ_j w_j |∇_j C|²,   ∇₁ = c_a[0] ∂C/∂f_a + c_b[0] ∂C/∂f_b, ∇₂ likewise with [1], ∇₀ = −∇₁ − ∇₂
```

k is each mode's stiffness per iteration, from the stiffness per step: 1 − (1 − k)^(1/iterations).

## Data layout

The positions are GPU PBD's: one texel a particle (particle `j · columns + i` at texel `(i, j)`), the current positions, the previous ones (the substep's start, which also gives Verlet's velocity) and a spare for ping-pong; w counts the pushes out of the obstacles over a substep, for the friction. A texture holds whether each particle is pinned (r) and its mass (g). GPU SBD adds the rest shape, three textures made once on the CPU (`GridSbd::Init`):

| texture | at texel k | x | y | z | w |
|---|---|---|---|---|---|
| triangle 0 | the quad whose first corner is k, its first triangle | c₀.x | c₀.y | c₁.x | c₁.y |
| triangle 1 | the same quad, its second triangle | c₀.x | c₀.y | c₁.x | c₁.y |
| bending rest | the triples that start at k | along the row | along the column | | |

Q⁻¹ is computed as `SbdSolver::Init` computes it: in each triangle's plane, a 2D material frame whose first axis is the warp (x) projected into the triangle. Every pass writes only the positions, so in the web app too a pass draws into one plain target.

## A substep

```
1. pbd/integrate.frag    x' = x + d (h / h_last) (x − x_prev) + g h²       d = velocity_damping^(h / (1/60 s))
2. iterations × either
     8 × triangles.frag    one group of triangles: their stretch, shear (and area) constraints     Gauss-Seidel
     6 × bending.frag      one group of triples: PBD's triangle bending
   or 1 × jacobi.frag      every triangle and triple from the iteration's start, the mean        Jacobi
   the last pass then: the mouse (a fraction of the way to the target), the obstacles (w += the push)
3. self-collision         GPU PBD's, on the positions (#76)                                   if on
4. pbd/friction.frag      Coulomb's friction with the obstacles                              contact scenes
```

**1. The prediction** is GPU PBD's Verlet pass with its damping set to d · h / h_last: PBD's velocity damping over the substep, and Verlet's velocity of the last substep's length. The CPU SBD also pulls each velocity towards the cloth's rigid motion (`k_damp`, 0.00125 a step), which needs the cloth's centre of mass, momentum and inertia; GPU SBD leaves that out, as GPU PBD does.

**The mouse** is PBD's zero-length constraint on the dragged free particle, moving it a fraction of the way to the target (stiffness 0.5 a step); then the obstacles push every particle out. Both come once an iteration, after all the constraints, as `SbdSolver` has them, in the iteration's last pass (`finish` in `strain.glsl`). With no bending stiffness the bending passes are skipped, except the last, which still carries the mouse and the obstacles.

**3 and 4.** GPU PBD's self-collision on the positions (see [[Self-Collision on the GPU]]) keeps the layers apart after the solver in each substep, and Coulomb's friction with the obstacles follows in the contact scenes, the passes GPU PBD and GPU XPBD run too.

**A note on GLSL's %.** In GLSL the result of % is undefined when an operand is negative (C++ gives −1 for −1 % 3; a GPU may give anything). Finding a particle's triple computes the start's coordinate mod 3, so it is written (at + 3 − f) % 3 with both operands positive; the first version, ((at − f) % 3 + 3) % 3, put some particles in two triples on a GPU and moved them twice.

## Passes

With the defaults (one step of 10 iterations a frame, every mode but the area on), a step is 1 prediction pass and 140 constraint passes; 10 substeps in a contact scene, 1,410 passes a 1/60 s step (plus the friction, and the self-collision when it is on). With Jacobi, 11 passes a step, though it needs more iterations for the same stiffness.

## Checking the GPU against the CPU

`OpenCloth_SBD_GLSL_GPGPU --check N` (`--jacobi` for Jacobi), and `openclothApp.checkGpu(N, 'sbd')` in the browser's console (`openclothGpu.check(N)` on the GPU page), run N steps on the GPU and on `GridSbd` from the same start and print the largest distance between them. The GPU computes in float, the CPU in double. `GridSbd` differs from the CPU method `opencloth::SbdSolver` in the order of the triangles and triples (group by group), in the prediction from positions (Verlet) rather than velocities, and in having no pull towards the rigid motion.

## Compared with GPU PBD and GPU XPBD

| | GPU PBD | GPU XPBD | GPU SBD |
|---|---|---|---|
| constraints | the springs' lengths | the springs' lengths, with compliance | each triangle's strain: stretch u and v, shear, area; PBD's triangle bending |
| stiffness | per iteration (0 to 1) | 1/ks (N/m) | per step (0 to 1), each mode its own |
| anisotropy | no | no | the warp and the weft apart |
| solver | Jacobi | 12 groups of springs, or Jacobi | 8 groups of triangles and 6 of triples, or Jacobi |
| passes per 1/60 s (0.1 scene, defaults) | 84 | 250 | 141 |

## References

1. M. Müller, N. Chentanez, T.-Y. Kim and M. Macklin, **"Strain Based Dynamics"**, *Eurographics / ACM SIGGRAPH Symposium on Computer Animation (SCA)*, 2014, pp. 149–157 ([doi:10.2312/sca.20141133](https://doi.org/10.2312/sca.20141133)): the strain constraints, the modified stretch solved in one projection and the normalised shear.
2. M. M. Movania, **"Simulating Soft Bodies Using Strain Based Dynamics"**, in E. Lengyel (ed.), *Game Engine Gems 3*, A K Peters, 2016, pp. 159–181: an implementation for cloth and tetrahedral meshes, the first forms of the constraints (S_ii − 1, S_ij).
3. M. Kelager, S. Niebe and K. Erleben, **"A Triangle Bending Constraint Model for Position-Based Dynamics"**, *VRIPHYS 2010*, pp. 31–37 ([doi:10.2312/PE/vriphys/vriphys10/031-037](https://doi.org/10.2312/PE/vriphys/vriphys10/031-037)): the bending of the triples.
4. M. Macklin, M. Müller, N. Chentanez and T.-Y. Kim, **"Unified Particle Physics for Real-Time Applications"**, *ACM Transactions on Graphics* 33(4) (SIGGRAPH 2014), 153:1–153:12 ([doi:10.1145/2601097.2601152](https://doi.org/10.1145/2601097.2601152)): a parallel (Jacobi) position-based solver, the corrections averaged by the number of constraints.
5. S. Green, **"Stupid OpenGL Shader Tricks"**, NVIDIA, Game Developers Conference 2003: position-based cloth in fragment shaders, whose Verlet pass GPU SBD predicts with (see [[Position-Based Cloth on the GPU]]).

_Last modified: 26 December 2026_
