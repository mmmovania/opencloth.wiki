Vertex block descent in GLSL fragment shaders: **GPU VBD** (#79). Vertex block descent [1] finds implicit Euler's step by Gauss-Seidel over the particles: each particle in turn moves by one Newton step on its own 3 × 3 block, with its neighbours held, and every such move lowers the step's variational energy. Particles that share no energy do not depend on each other, so with the particles coloured, all those of a colour move at once. On the GPU that is one fragment pass a colour. The CPU method is [[Vertex Block Descent]].

* **In the browser,** on a page of its own, `web/WebGLOpenClothGPUVBD.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUVBD.html)), and as the method **GPU VBD (GLSL)** of the web app ([26](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=26)). It uses `web/app/gpu_method.js` (three.js render targets, GLSL ES 3.0).
* **In C++:** the demo `OpenCloth_VBD_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_VBD_GLSL_GPGPU` with CMake), `demos/vbd_glsl/main.cpp`, and the same method in the C++ app. It uses `demos/common/gpu_vbd.h` (OpenGL 3.3).

The shaders are in `shaders/vbd/`, written once for both apps; y comes from GPU PBD's prediction pass (`shaders/pbd/integrate.frag`). `opencloth::GridVbd` (`core/include/opencloth/grid_vbd.h`, and `GridVbd` in `web/app/core.js`) computes the same on the CPU, operation for operation.

## Five colours on the grid

The core's VBD colours any mesh greedily, each particle taking the lowest colour none of its neighbours has; on the grid with its bending springs that gives 7 colours. The grid allows fewer. Particle (i, j) of a layer gets the colour

```
colour = (i + 2 j) mod 5
```

A spring or a triangle joins particles whose offsets are (1, 0), (0, 1), (1, 1), (1, −1), (2, 0) or (0, 2), whose colours differ by 1, 2, 3, 4, 2 and 4 mod 5: never 0. So no spring and no StVK triangle has two particles of a colour, and 5 passes are one Gauss-Seidel sweep, each a fifth of the particles. Fewer would not do: four colours cannot colour even a 6 × 6 grid with these springs (an exhaustive search finds none), so five is the least.

## One particle's Newton step

`shaders/vbd/solve.frag` is `opencloth::VbdSolver::UpdateVertex` for one particle, the same terms in the same order:

```
f = −(m / h²)(x_i − y_i)                                  inertia
  − Σ springs   ks (l − rest) n  +  damping                  l = |x_i − x_o|, n along it
  − Σ triangles StVK's vertex gradient  +  damping           with "StVK"
  − the mouse                                                a zero-length spring, at most max_force
  + the contact                                              a penalty with smoothed friction
H = (m / h²) I + the blocks of the same terms
x_i += H⁻¹ f                                                  by cofactors; skipped if det H is about 0
```

* **The springs** (the default material): ks (500, 500, 600 N/m) along each, their Hessian block ks (n nᵀ + max(1 − rest / l, 0)(I − n nᵀ)), kept positive semidefinite by the clamp; Rayleigh damping with β = −kd / ks (kd −0.25, VBD's) on the relative displacement since the substep's start, β ks n nᵀ / h in H.
* **StVK** ("material" StVK): the particle's up to 6 triangles of the grid's quads (found as GPU SBD and GPU PD find them, `shaders/common/triangles.glsl`), each `StvkVertex`'s gradient and 3 × 3 block (`shaders/vbd/stvk.glsl`, Lamé parameters from Young's modulus 1000 N/m and Poisson's ratio 0.3), the block made positive semidefinite by Jacobi rotations (a port of `SymmetricEigen`, as GLSL ES 3.0 has no arrays of arrays it works on a mat3), with damping β = 0.0005 s; the bending springs as above.
* **The contact.** Before the iterations, `shaders/vbd/contacts.frag` pushes each particle's y out of the obstacles and keeps the target, the push's direction n and whether there was one. In the solve, a particle behind its target's plane, depth d = n · (target − x) > 0, gets k d n (k 10⁴ N/m) and k n nᵀ, and friction: the tangential displacement u since the start, a force of at most μ k d against u, smoothed below |u| = ε_v h (ε_v 0.01 m/s) as the CPU VBD smooths it, with its block.

A pinned particle does not move. A dragged one follows the mouse in y and keeps moving towards it in the solve.

## Data layout

The positions are GPU PBD's: one texel a particle (particle `j · columns + i` at texel `(i, j)`), the substep's start (Verlet's velocity) and the current positions, and a third texture for the ping-pong. y is a texture of its own, the initial guess and the inertia's target. The contacts are one render target of three textures (three.js draws a pass into one render target):

| texture | x | y | z | w |
|---|---|---|---|---|
| contact 0 | the target: y pushed out | | | 1: a contact |
| contact 1 | n, along the push | | | the friction μ |
| contact 2 | the surface's velocity (0: the obstacles do not move) | | | |

StVK adds GPU PD's three textures of the rest shape (each quad's two triangles' Dm⁻¹ and areas, at its first corner), made once on the CPU (`GridTriangleRests` in `opencloth/grid_triangles.h`, now shared by `GridPd` and `GridVbd`).

## A substep

```
1. pbd/integrate.frag      y = x + (h / h_last)(x − x_prev) + h² g; a pinned or dragged particle at its target
2. vbd/contacts.frag       each particle's contact at y
3. iterations × 5 colours  vbd/solve.frag: the particles of the colour a Newton step each
   the very last pass:     every particle pushed out of the obstacles
4. self-collision          GPU PBD's, on the positions (#76)                         if on
```

The first solve reads y and writes the current positions (the substep's start becomes the previous ones by a swap); the others go back and forth between the current and the spare texture, each pass copying the particles of the other colours as they are. Unlike GPU PBD, XPBD, SBD and PD there is no friction pass: the friction is in the Newton step. Like the CPU VBD's options, the initial guess is y (the CPU's default is its adaptive guess, which needs the last step's acceleration) and there is no Chebyshev acceleration (the apps leave it off).

## Passes

With the defaults (10 substeps of 2 iterations), a 1/60 s step is 120 passes: 10 × (y, the contacts, and 10 solves), plus the self-collision when it is on. Each solve reads a particle's 12 neighbours and, with StVK, its up to 6 triangles' 3 corners.

## Checking the GPU against the CPU

`OpenCloth_VBD_GLSL_GPGPU --check N` (`--stvk` for StVK), and `openclothApp.checkGpu(N, 'vbd')` in the browser's console (`openclothGpu.check(N)` on the GPU page), run N steps on the GPU and on `GridVbd` from the same start and print the largest distance between them. One step agrees within 4 µm with either material. Over more steps the two drift apart as float Verlet does (the GPU computes in float, the C++ twin in double): 0.36 mm after 10 steps, 1.5 mm after 20, centimetres after 60, as GPU Mass Spring Verlet's twin does.

## Compared with the CPU VBD and GPU PD

| | VBD (CPU) | GPU VBD | GPU PD |
|---|---|---|---|
| step | implicit Euler, by block coordinate descent | the same | implicit Euler, by local/global iterations |
| order | greedy colours (7 on the grid with bending springs) | (i + 2j) mod 5 | all particles at once (Jacobi) |
| energies | springs or StVK, contacts, self-contacts | springs or StVK, contacts; GPU PBD's self-collision | springs or strain projections |
| passes per 1/60 s (defaults) | — | 120 | 110 |

Its augmented form, with hard springs and contacts, is [[AVBD on the GPU]].

## References

1. A. H. Chen, Z. Liu, Y. Yang and C. Yuksel, **"Vertex Block Descent"**, *ACM Transactions on Graphics* 43(4) (SIGGRAPH 2024), article 116 ([doi:10.1145/3658179](https://doi.org/10.1145/3658179)): the method, graph colouring for the GPU, the per-vertex Newton step, penalty contacts with friction, the initial guesses.

_Last modified: 24 December 2026_
