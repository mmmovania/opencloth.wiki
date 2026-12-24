Projective dynamics in GLSL fragment shaders: **GPU PD** (#80). Projective dynamics [1, 2] finds implicit Euler's step by alternating a local step, every constraint projected onto its set, and a global step, one linear system whose matrix never changes. The CPU method factors that matrix once (see [[Projective Dynamics]]). On the GPU each iteration is instead one pass that does the local step and one Jacobi sweep of the global step together, accelerated across the iterations by Chebyshev's semi-iterative method, as Wang proposed for the GPU [3].

* **In the browser,** on a page of its own, `web/WebGLOpenClothGPUPD.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUPD.html)), and as the method **GPU PD (GLSL)** of the web app ([25](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=25)). It uses `web/app/gpu_method.js` (three.js render targets, GLSL ES 3.0).
* **In C++:** the demo `OpenCloth_PD_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_PD_GLSL_GPGPU` with CMake), `demos/pd_glsl/main.cpp`, and the same method in the C++ app. It uses `demos/common/gpu_pd.h` (OpenGL 3.3).

The shader is `shaders/pd/iterate.frag`, written once for both apps; y comes from GPU PBD's prediction pass (`shaders/pbd/integrate.frag`), which now also takes the mouse as a spring force. `opencloth::GridPd` (`core/include/opencloth/grid_pd.h`, and `GridPd` in `web/app/core.js`) computes the same on the CPU, operation for operation.

## What changes on the GPU

`opencloth::PdSolver` solves the global step (M/h² + L)(x − y) = b exactly, with a banded Cholesky factorisation made once: each solve is a forward and a backward substitution, each unknown waiting for the one before it. A fragment pass computes every texel at once, so it cannot substitute. Jacobi can: each particle's new value comes from its own row of the matrix and its neighbours' current values. One Jacobi sweep does not solve the global step, but projective dynamics does not need it solved: the local step changes b at every iteration anyway. So, as Wang [3] does, each iteration is one local step and one Jacobi sweep, and the iterations converge to the same implicit Euler step as the CPU's, only in more of them. Chebyshev's method blends each iterate with the one before last to make up much of the difference.

The two steps go into one pass. Particle i's row of the global step needs only its own constraints, which the local step projects anyway:

```
b_i   = Σ over its springs   w (rest (x_i − x_l) / |x_i − x_l| − (y_i − y_l))
      + Σ over its triangles w Σ_j c_i[j] (R_j − F(y)_j)          R: the nearest rotation to F(x)
A_ii  = m_i / h² + Σ over its springs w + Σ over its triangles w |c_i|²
A_il  = −w (a spring),  w c_i · c_l (a triangle)
x^_i  = y_i + (b_i − Σ_{l ≠ i, free} A_il (x_l − y_l)) / A_ii                one Jacobi sweep for x − y
x^(k+1)_i = ω_k (x^_i − x^(k−1)_i) + x^(k−1)_i                              Chebyshev, from the 4th iteration on
```

A pinned particle stays at y (its x − y is 0), and its springs and triangles count in its free neighbours' diagonals, as `PdSolver`'s matrix has them. Solving for x − y rather than x keeps the large, nearly cancelling terms m y / h² out of the float sums, as the CPU solver does.

The constraints are the CPU PD's, either material:

* **the springs** (the default): each of the grid's springs projected to its rest length, weight ks (500, 500, 600 N/m), the mass-spring methods' springs [1];
* **the strain:** each of MakeGrid's triangles, its deformation gradient F projected to the nearest rotation (the closed form of `opencloth::PolarRotation`), weight 2 μ times its area (μ from Young's modulus 1000 N/m and Poisson's ratio 0.3), with the bending springs [2].

## Chebyshev's ω

From the delay on (4 iterations, `PdSolver`'s), ω₀ = 2 / (2 − ρ²), then ω_k = 4 / (4 − ρ² ω_{k−1}), the same sequence for every substep, so the host computes it and sets it as a uniform per pass. ρ should be the spectral radius of the Jacobi sweep. Wang [3] estimates it by running the simulation. Here, by default, it is a bound computed from the masses, h and the weights: Gershgorin's, the largest sum over a free particle's row of |A_il| / A_ii, at most 0.99. An overestimated ρ makes Chebyshev overshoot and an underestimated one only slows it, so a bound errs on the side that matters, and it follows h and the stiffness by itself. It can also be set by hand, or turned off. For the 0.1 scene's 1/600 s substeps the bound is 0.79 with the springs and 0.73 with the strain.

## Data layout

The positions are GPU PBD's: one texel a particle (particle `j · columns + i` at texel `(i, j)`); the previous positions (the substep's start, which also gives Verlet's velocity); y, a texture of its own; and three textures that take turns holding Chebyshev's iterates x^(k−1), x^k and x^(k+1). A pass writes one of them from the other two, and no copies are needed. Iteration 0 reads y for both x^0 and x^(−1). A texture holds whether each particle is pinned (r) and its mass (g). The strain material adds three textures of the rest shape, made once on the CPU (`GridPd::Init`):

| texture | at texel k | x | y | z | w |
|---|---|---|---|---|---|
| triangle 0 | the quad whose first corner is k, its first triangle | Dm⁻¹[0][0] | Dm⁻¹[0][1] | Dm⁻¹[1][0] | Dm⁻¹[1][1] |
| triangle 1 | the same quad, its second triangle | Dm⁻¹[0][0] | Dm⁻¹[0][1] | Dm⁻¹[1][0] | Dm⁻¹[1][1] |
| areas | the quad's two triangles | the first's (m²) | the second's | | |

A particle finds its triangles as GPU SBD does, one in each of the 8 groups of quad parity and triangle: `shaders/common/triangles.glsl`, shared by both (and `opencloth/grid_triangles.h` on the CPU).

## A substep

```
1. pbd/integrate.frag    y = x + (h / h_last)(x − x_prev) + h² (g + f_mouse / m)       the mouse a spring force
2. iterations × pd/iterate.frag   the local step and one Jacobi sweep, then Chebyshev's blend
   the last pass then: the obstacles (w += the push)
3. self-collision        GPU PBD's, on the positions (#76)                          if on
4. pbd/friction.frag     Coulomb's friction with the obstacles                     contact scenes
```

**1. y** is GPU PBD's prediction pass with its damping set to h / h_last (Verlet's velocity of the last substep's length), plus the mouse: like `PdSolver`, GPU PD drags a free particle with `MouseSpring`'s force (ks, kd, its largest force), with the velocity (x − x_prev) / h_last. The other position-based GPU methods leave that uniform at 0 and drag with a constraint. There is no damping besides implicit Euler's own.

**3 and 4** are the passes GPU PBD, XPBD and SBD run too: the self-collision on the positions (see [[Self-Collision on the GPU]]) and, in the contact scenes, Coulomb's friction with the obstacles.

**A note on GLSL's atan.** The nearest rotation takes 0.5 · atan(2 b, a − d) of FᵀF's entries. At rest b = 0 and a = d, and GLSL leaves atan(0, 0) undefined (C++'s atan2 gives 0), so the shader gives 0 itself there.

## Passes

With the defaults (10 substeps of 10 iterations), a 1/60 s step is 110 passes (plus the friction in a contact scene, and the self-collision when it is on). Each iteration pass reads a particle's 12 neighbours and, with the strain, its up to 6 triangles.

## Checking the GPU against the CPU, and the CPU against PdSolver

`OpenCloth_PD_GLSL_GPGPU --check N` (`--strain` for the strain material), and `openclothApp.checkGpu(N, 'pd')` in the browser's console (`openclothGpu.check(N)` on the GPU page), run N steps on the GPU and on `GridPd` from the same start and print the largest distance between them. The GPU computes in float, the CPU in double.

`--check` also shows that `GridPd` goes to `PdSolver`'s step. From the cloth swinging after a second, it runs one step of both, `GridPd` with the Jacobi sweeps and `PdSolver` with the exact global step, for 10, 100 and 1000 iterations each, and prints how far apart they end:

| one step of | 10 iterations | 100 | 1000 |
|---|---|---|---|
| 1/600 s (a substep here) | 9 µm | under 1 µm | under 1 µm |
| 1/60 s | 1.2 cm | 1.0 cm | 0.46 mm |

With the 0.1 scene's substeps, 10 iterations are already within 9 µm of the exact global step. One long step of 1/60 s needs hundreds, as the Jacobi sweep's spectral radius approaches 1 when m/h² is small next to the springs. That is the reason for the substeps.

## Compared with the CPU PD and GPU Implicit Euler

| | PD (CPU) | GPU PD | GPU Implicit Euler |
|---|---|---|---|
| step | implicit Euler, by local/global iterations | the same | implicit Euler, linearised once per step |
| global step | banded Cholesky, factored once | one Jacobi sweep an iteration, Chebyshev accelerated | — |
| linear solver | exact solves | (fused with the local step) | conjugate gradients |
| passes per 1/60 s (defaults) | — | 110 | about 400 |

## References

1. T. Liu, A. W. Bargteil, J. F. O'Brien and L. Kavan, **"Fast Simulation of Mass-Spring Systems"**, *ACM Transactions on Graphics* 32(6) (SIGGRAPH Asia 2013) ([doi:10.1145/2508363.2508406](https://doi.org/10.1145/2508363.2508406)): the local/global solver for springs.
2. S. Bouaziz, S. Martin, T. Liu, L. Kavan and M. Pauly, **"Projective Dynamics: Fusing Constraint Projections for Fast Simulation"**, *ACM Transactions on Graphics* 33(4) (SIGGRAPH 2014), 154:1–154:11 ([doi:10.1145/2601097.2601116](https://doi.org/10.1145/2601097.2601116)): constraints as projections onto sets, the strain constraints.
3. H. Wang, **"A Chebyshev Semi-Iterative Approach for Accelerating Projective and Position-based Dynamics"**, *ACM Transactions on Graphics* 34(6) (SIGGRAPH Asia 2015) ([doi:10.1145/2816795.2818063](https://doi.org/10.1145/2816795.2818063)): the global step by Jacobi on the GPU, and Chebyshev's acceleration with an estimated spectral radius.
4. H. Wang and Y. Yang, **"Descent Methods for Elastic Body Simulation on the GPU"**, *ACM Transactions on Graphics* 35(6) (SIGGRAPH Asia 2016) ([doi:10.1145/2980179.2980236](https://doi.org/10.1145/2980179.2980236)): projective dynamics and its accelerated form seen as descent methods, preconditioned by Jacobi with Chebyshev, on the GPU.

_Last modified: 24 December 2026_
