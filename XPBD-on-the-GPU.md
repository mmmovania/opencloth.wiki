Extended position based dynamics on the grid's springs in GLSL fragment shaders: **GPU XPBD** (#78). XPBD [1] gives each constraint a compliance, the inverse of a real stiffness, and a Lagrange multiplier that adds up over a step's iterations, so the cloth is as stiff as its springs say however many iterations it gets (see [[XPBD]] for the method on the CPU). With many small substeps of one or two iterations ("small steps" [2]) it converges quickly.

* **In the browser,** on a page of its own, `web/WebGLOpenClothGPUXPBD.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUXPBD.html)), and as the method **GPU XPBD (GLSL)** of the web app ([23](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=23)). It uses `web/app/gpu_method.js` (three.js render targets, GLSL ES 3.0).
* **In C++:** the demo `OpenCloth_XPBD_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_XPBD_GLSL_GPGPU` with CMake), `demos/xpbd_glsl/main.cpp`, and the same method in the C++ app. It uses `demos/common/gpu_xpbd.h` (OpenGL 3.3).

The shaders are in `shaders/xpbd/`, written once for both apps; the prediction and the friction are GPU PBD's (`shaders/pbd/`). `opencloth::GridXpbd` (`core/include/opencloth/grid_xpbd.h`, and `GridXpbd` in `web/app/core.js`) computes the same on the CPU, operation for operation.

## What changes on the GPU

`opencloth::XpbdSolver` takes the constraints one after another (Gauss-Seidel): each one sees the corrections of those before it. A fragment pass computes every texel at once from the textures as they were when the pass began, and a fragment writes only its own particle. Two ways around that:

* **Groups of springs that share no particle (Gauss-Seidel, the default).** The grid's springs run in 6 directions: (1,0), (0,1), (1,1), (1,−1) (structural and shear) and (2,0), (0,2) (bending). Each direction splits in two by the parity of the column or row where a spring starts (of half the column or row for the bending springs, which span two). In each of these **12 groups** every particle has at most one spring, so solving a whole group at once gives exactly what solving its springs one after another gives. One pass solves a group (`group.frag`), and 12 passes are one iteration: the CPU's sweep with the springs in another order. These are the groups GPU IMEX applies its exact damping in (see [[IMEX on the GPU]]). Colouring the constraints rather than the particles is what XPBD needs: its update is per constraint, moving both ends at once with one multiplier. A colouring of the particles (nine colours on the grid, (i mod 3, j mod 3), so that no two particles of a colour share a spring) suits a solver that moves one particle against fixed neighbours, as Vertex Block Descent does (#79).
* **Every spring at once (Jacobi).** One pass an iteration (`jacobi.frag`): each spring's change of multiplier from the positions and multipliers of the iteration's start, each particle moved by the sum of its springs' corrections. A particle has up to 12 springs, and their summed corrections overshoot, so they are scaled by a relaxation ω (0.25 by default), the multipliers too. Macklin et al. [3] average a particle's corrections by its number of constraints instead, with over-relaxation; one ω for every particle keeps the multipliers and the positions consistent (each multiplier changes by ω Δλ, each position by ω times the sum of the Δλ that moved it). Fewer passes, but more iterations for the same stiffness.

## Data layout

The positions are GPU PBD's: one texel a particle (particle `j · columns + i` at texel `(i, j)`), the current positions, the previous ones (the substep's start, x_n, which also gives Verlet's velocity) and a spare for ping-pong; w counts the pushes out of the obstacles over a substep, for the friction. A texture holds whether each particle is pinned (r) and its mass (g). GPU XPBD adds the multipliers, two textures, each twice for ping-pong:

| texture | x | y | z | w |
|---|---|---|---|---|
| lambda 0 | (1,0) | (0,1) | (1,1) | (1,−1) |
| lambda 1 | (2,0) | (0,2) | the mouse's (the dragged particle's texel) | |

A spring's multiplier is kept at the particle it starts from, in its direction's channel. A group pass changes only one direction, so it writes the positions and the one lambda texture of that direction (two render targets); the Jacobi pass writes all three.

## A substep

```
1. pbd/integrate.frag    x' = x + (h / h_last) (x − x_prev) + g h²                  x_n = x; a pinned particle stays or follows the mouse
                         the multipliers cleared to 0
2. iterations × either
     12 × group.frag     the springs of one group: per spring a → b                  Gauss-Seidel
                           n = (x_a − x_b) / |x_a − x_b|,  C = |x_a − x_b| − rest
                           Δλ = (−C − α̃ λ − γ n·((x_a − x_n,a) − (x_b − x_n,b))) / ((1 + γ)(w_a + w_b) + α̃)
                           x_a += w_a Δλ n,  x_b −= w_b Δλ n,  λ += Δλ
     or 1 × jacobi.frag  every spring's Δλ from the iteration's start;                Jacobi
                         x += ω Σ corrections, λ += ω Δλ
   the last pass then: the mouse, a zero-length spring constraint, |λ| ≤ max_force h²
                       the obstacles (collision/obstacles.glsl), w += the push
3. self-collision        GPU PBD's, on the positions (#76)                            if on
4. pbd/friction.frag     Coulomb's friction with the obstacles                       contact scenes
```

α̃ = 1 / (ks h²) and γ = β / h with β = −kd / ks, per kind of spring (structural, shear, bending); w = 1/m, 0 for a pinned particle. A kind with ks 0 is no constraint (the CPU XPBD made it a rigid one, compliance 0; now it skips it too).

**1. The prediction** is GPU PBD's Verlet pass with its damping set to h / h_last: x + h v with v = (x − x_prev) / h_last, which is XPBD's v += h g, x' = x + h v, also when the substep's length changes from one step to the next. It needs no velocity texture, and the substep's start x_n stays in the previous positions for the damping term and the friction.

**2. A spring in both of its fragments.** The spring's two ends are two fragments. Each one reads the same texels, the two positions, their x_n, the two inverse masses and the multiplier at the start, and computes the same Δλ (`spring_dlambda` in `spring.glsl`); each moves itself by its end's share, and the start writes the new multiplier. No fragment writes another's texel, and nothing is added up from several passes. In a group pass a particle finds whether it starts a spring of the group (to c + dir) or ends one (from c − dir); in the Jacobi pass it takes all 12.

**The mouse** is XPBD's zero-length spring constraint on the dragged free particle, with its own multiplier, clamped so that its force |λ| / h² stays below the mouse spring's max_force; then the obstacles push every particle out. Both come once an iteration, after all the springs, as `XpbdSolver` has them, in the iteration's last pass (`finish` in `spring.glsl`). The group passes of a kind with no stiffness are skipped, except the last group pass, which still carries the mouse and the obstacles.

**3 and 4.** GPU PBD's self-collision on the positions (see [[Self-Collision on the GPU]]) keeps the layers apart after the solver in each substep, and Coulomb's friction with the obstacles follows in the contact scenes, both the passes GPU PBD runs. In C++ both methods share them as `GpuPositionMethod`, in the web app as `positionSelf`.

**In the web app** a three.js pass draws into the textures of one render target only. A group pass writes the positions and one lambda texture together, so these come in pairs of render targets, (positions, lambda 0) and (positions, lambda 1), and the positions move between them from pass to pass; the Jacobi pass has (positions, lambda 0, lambda 1). The substep's start is then a copy (a pass), and the positions are copied into a plain target before the self-collision or the friction. The C++ app attaches any textures to a pass and copies nothing.

## Passes

With the defaults (10 substeps of 2 iterations, every kind of spring on), a substep is 1 prediction pass and 24 group passes, 250 a 1/60 s step (plus the friction in a contact scene, and the self-collision when it is on; the web app 1 copy more a substep). With Jacobi, 3 passes a substep, 30 a step, though it needs more iterations for the same stiffness.

## Checking the GPU against the CPU

`OpenCloth_XPBD_GLSL_GPGPU --check N` (`--jacobi` for Jacobi), and `openclothApp.checkGpu(N, 'xpbd')` in the browser's console (`openclothGpu.check(N)` on the GPU page), run N steps on the GPU and on `GridXpbd` from the same start and print the largest distance between them. The GPU computes in float, the CPU in double. `GridXpbd` differs from the CPU method `opencloth::XpbdSolver` in the springs' order (group by group), in the prediction from positions (Verlet) rather than velocities, and in having no triangle bending: its bending is the bending springs'.

## Compared with GPU PBD

| | GPU PBD | GPU XPBD |
|---|---|---|
| stiffness | per iteration (0 to 1): stiffer with more iterations | compliance 1/ks (N/m): the same for any number of iterations |
| masses | none | the particles' (the fabric's weight) |
| solver | Jacobi, the mean of a particle's corrections, over-relaxed | Gauss-Seidel in 12 groups of springs, or Jacobi under-relaxed |
| damping | of the velocity, per step | along each spring, β = −kd/ks |
| passes per 1/60 s (defaults) | 4 substeps × (1 + 20) = 84 | 10 substeps × (1 + 24) = 250 |

## References

1. M. Macklin, M. Müller and N. Chentanez, **"XPBD: Position-Based Simulation of Compliant Constrained Dynamics"**, *Motion in Games (MIG '16)*, 2016, pp. 49–54 ([doi:10.1145/2994258.2994272](https://doi.org/10.1145/2994258.2994272)): the compliance, the multipliers and the damping term.
2. M. Macklin, K. Storey, M. Lu, P. Terdiman, N. Chentanez, S. Jeschke and M. Müller, **"Small Steps in Physics Simulation"**, *ACM SIGGRAPH / Eurographics Symposium on Computer Animation (SCA '19)*, 2019 ([doi:10.1145/3309486.3340247](https://doi.org/10.1145/3309486.3340247)): many substeps of one iteration.
3. M. Macklin, M. Müller, N. Chentanez and T.-Y. Kim, **"Unified Particle Physics for Real-Time Applications"**, *ACM Transactions on Graphics* 33(4) (SIGGRAPH 2014), 153:1–153:12 ([doi:10.1145/2601097.2601152](https://doi.org/10.1145/2601097.2601152)): a parallel (Jacobi) position-based solver on the GPU, the corrections averaged by the number of constraints.
4. S. Green, **"Stupid OpenGL Shader Tricks"**, NVIDIA, Game Developers Conference 2003: position-based cloth in fragment shaders, whose Verlet pass GPU XPBD predicts with (see [[Position-Based Cloth on the GPU]]).

_Last modified: 24 December 2026_
