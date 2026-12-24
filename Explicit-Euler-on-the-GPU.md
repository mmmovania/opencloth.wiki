The mass-spring cloth of the 0.1 demos `OpenCloth_ExplicitEuler` and `OpenCloth_SemiImplicit` in GLSL fragment shaders: **GPU Explicit Euler** and **GPU Semi-implicit Euler**, and the other two integrators of `OpenCloth_ExplicitEuler`, **GPU Midpoint** and **GPU RK4** (#77). Every particle sums the forces of its own springs and moves on its own, the point-centric layout of Georgii and Westermann [1], so a pass needs no scatter. The two Euler methods differ in one line: explicit (forward) Euler moves a particle with its old velocity, semi-implicit (symplectic) Euler with its new one [2]. Midpoint and RK4 evaluate the forces 2 and 4 times a substep, one pass each ([below](#midpoint-and-rk4-one-pass-a-stage)).

* **In the browser,** on pages of their own: `web/WebGLOpenClothGPUExplicit.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUExplicit.html)), `web/WebGLOpenClothGPUSemiImplicit.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUSemiImplicit.html)), `web/WebGLOpenClothGPUMidpoint.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUMidpoint.html)) and `web/WebGLOpenClothGPURK4.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPURK4.html)); and as the methods **GPU Explicit Euler (GLSL)**, **GPU Semi-implicit Euler (GLSL)**, **GPU Midpoint (GLSL)** and **GPU RK4 (GLSL)** of the web app ([18](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=18), [19](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=19), [20](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=20), [21](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=21)). They use `web/app/gpu_method.js` (three.js render targets, GLSL ES 3.0).
* **In C++:** the demos `OpenCloth_ExplicitEuler_GLSL(GPGPU)`, `OpenCloth_SemiImplicit_GLSL(GPGPU)`, `OpenCloth_Midpoint_GLSL(GPGPU)` and `OpenCloth_RK4_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (the same names with `_GPGPU` instead of `(GPGPU)` with CMake), one source, `demos/explicit_glsl/main.cpp`, the others built with `OPENCLOTH_SEMI_IMPLICIT`, `OPENCLOTH_MIDPOINT` and `OPENCLOTH_RK4`; and the same methods of the C++ app. They use `demos/common/gpu_explicit.h` (OpenGL 3.3).

The shaders are in `shaders/`, written once for both apps (see `shaders/README.md`). `opencloth::GridExplicitEuler` (`core/include/opencloth/grid_explicit_euler.h`, and `GridExplicitEuler` in `web/app/core.js`) computes the same on the CPU, operation for operation.

## Data layout

As in [[Implicit Euler on the GPU]], the state is two textures of one render target, one texel a particle (particle `j · columns + i` at texel `(i, j)`):

* the positions (xyz),
* the velocities (xyz),

and a pass writes both at once (multiple render targets), ping-pong between two such targets. A third texture holds whether each particle is pinned (r) and its mass (g); a fourth, where each held particle of a contact scene started. Several cloths, such as the three layers of contact scene 5, lie one grid above the other in the same textures.

## One pass a substep

`shaders/explicit_euler/step.frag`, for each particle:

```
f  = m (g + damping v)                                 shaders/mass_spring/forces.glsl
   + Σ over its 12 springs  (−ks (l − rest) + kd (v − vⱼ)·d / l) d / l
   + the mouse spring (its force limited)
v' = v + h f / m
x' = x + h v      explicit Euler       (IntegrateExplicitEuler)
x' = x + h v'     semi-implicit Euler  (IntegrateSemiImplicitEuler)
```

then the obstacles (`shaders/collision/respond.glsl`): the particle is pushed out of the ground, the ellipsoid, the spinning sphere or the funnel's distance field, its velocity into the surface stops, and along it Coulomb's friction relative to the surface acts (the contact scenes) or the 0.1 demos' model, which keeps 1 − friction of it. A pinned particle stops, follows the mouse while it is dragged, or moves as the scene holds it (the twisted ribbon's ends).

The 12 springs are the structural, shear and bending neighbours on the grid (`shaders/common/grid.glsl`), with the `ks` and `kd` of `opencloth::ComputeForces` (kd negative is damping). The force is the same file GPU Mass Spring Verlet uses ([[Verlet Integration on the GPU]]); Verlet gives it the velocity `(x − x_prev)/h`, these methods their velocity texture.

## Midpoint and RK4: one pass a stage

`opencloth::IntegrateMidpoint` and `IntegrateRK4` take a substep in stages [3, 4]. At each stage the state (x, v) being evaluated gives the slope k = (v, f/m), with the force f of `forces.glsl` at that state, and the next state to evaluate is the substep's start plus a fraction of the step along k:

```
midpoint   k₁ at (x₀, v₀)              k₂ at (x₀, v₀) + h/2 k₁        new state (x₀, v₀) + h k₂
RK4        k₁ at (x₀, v₀)              k₂ at (x₀, v₀) + h/2 k₁
           k₃ at (x₀, v₀) + h/2 k₂     k₄ at (x₀, v₀) + h k₃          new state (x₀, v₀) + h/6 (k₁ + 2k₂ + 2k₃ + k₄)
```

A fragment pass can only write its own texels, and every particle's force needs its neighbours' state at the same stage, so each stage is one pass over all particles: `shaders/explicit_euler/stage.frag`. It reads the state being evaluated (the force reads the neighbours from it), the start of the substep and, for RK4, the running sum, and writes four textures at once (multiple render targets):

```
k      = (v, f / m)                    a pinned particle's k is 0: it stays, at rest
next   = (x₀, v₀) + ch · k             outputs 0, 1: the state the next stage evaluates
sum    = base + w · k                  outputs 2, 3: base = the last stage's sum, or (x₀, v₀)
```

with the host's `ch` and `w` for each stage: `ch` h/2 for midpoint's first stage (its sum is not needed: two render targets only), and `ch` h/2, h/2, h with `w` h/6, h/3, h/3 for RK4's first three. The last stage writes `base + w · k` (midpoint: (x₀, v₀) + h k₂; RK4: the sum + h/6 k₄) as the new state, then the obstacles (`respond.glsl`) and the pinned, dragged and held particles exactly as `step.frag` does. RK4's sum starts from (x₀, v₀) so that its last stage needs only five textures (the CPU adds the four slopes first and then x₀: the same up to rounding). The state textures and the stage textures ping-pong; then the strain-limiting passes follow as for the Euler methods.

So a substep is 3 passes for midpoint (2 stages and strain limiting) and 5 for RK4, against 2 for explicit Euler, each stage reading the 12 neighbours once. The CPU twin, `GridExplicitEuler` with `integrator` `kMidpoint` or `kRK4`, runs the CPU's own `IntegrateMidpoint` and `IntegrateRK4` with the grid's forces.

## Strain limiting

After the step, Provot's strain limiting [5] in Jacobi passes (`shaders/implicit_euler/strain_limit.frag`, the passes of GPU Implicit Euler): each structural and shear spring longer than 110 % of its rest length gives each of its free ends half the excess (all of it if the other end is pinned), each particle moves by the mean over its stretched springs, and its velocity changes by that correction over `h`, as `opencloth::LimitStrain` changes it. The CPU methods sweep the springs once, one after another; a fragment can only move its own particle, so the GPU takes one Jacobi pass per substep by default ("strain passes" sets more).

## Substeps

Explicit methods are stable only below a step. The springs' damping `kd` is per spring, so per kilogram it grows as the particles get lighter, and the stiffest mode of the cloth needs ever smaller steps. As the CPU methods do, **auto substeps** raises the substeps to the stable step for the springs' rates (`opencloth::ExplicitStableStep`, `SemiImplicitStableStep`, with a 5 % margin): the defaults are 48 substeps for explicit Euler (kd −1 N s/m) and 24 for semi-implicit Euler (kd −0.25), which keeps an undamped spring from growing up to `h ω = 2` and so needs about half the substeps. Midpoint and RK4 have explicit Euler's defaults and its stable step, as the CPU method has them (`OpenCloth_ExplicitEuler`'s integrator menu); that is safe, since their regions of stability contain explicit Euler's [3]. The rates depend on the springs' directions, so they are **followed as the cloth folds** (`opencloth::SpringRateFollower`): every 4 steps the positions are read back and 10 power iterations, started from the last top modes, estimate them again. A cloth folded flat on the floor lines several springs of a particle up and their rates add along one direction: in contact scene 4 the rates of the cloth at the start asked for 136 substeps, the crumpled corner needed about 163, and GPU Midpoint, at the edge of its stable step, blew up until the substeps followed the rates (the CPU methods follow them the same way). A substep is two passes (three for midpoint, five for RK4), so a 1/60 s step is about 96 passes for explicit Euler, 48 for semi-implicit Euler, 144 for midpoint and 240 for RK4 at the defaults, and a normals pass for drawing.

## Checking the GPU against the CPU

`OpenCloth_ExplicitEuler_GLSL_GPGPU --check N`, `OpenCloth_SemiImplicit_GLSL_GPGPU --check N`, `OpenCloth_Midpoint_GLSL_GPGPU --check N` and `OpenCloth_RK4_GLSL_GPGPU --check N`, and `openclothApp.checkGpu(N, 'explicit')`, `'semi'`, `'midpoint'` or `'rk4'` in the browser's console (`openclothGpu.check(N)` on the GPU pages), run N steps on the GPU and on `GridExplicitEuler` from the same start and print the largest distance between them. The GPU computes in float, the CPU in double; as for the other GPU methods, the distance grows once the cloth slides over the ellipsoid, where rounding is amplified.

## Compared with the others

| | GPU Mass Spring Verlet | GPU Explicit Euler | GPU Semi-implicit Euler | GPU Midpoint | GPU RK4 | GPU Implicit Euler |
|---|---|---|---|---|---|---|
| state | positions, previous positions | positions, velocities | positions, velocities | positions, velocities (+ one stage state) | positions, velocities (+ stage states and the sum) | positions, velocities |
| time integration | position Verlet | forward Euler | symplectic Euler | midpoint (RK2) | classic Runge-Kutta | backward Euler, conjugate gradients |
| force evaluations a substep | 1 | 1 | 1 | 2 | 4 | one per CG iteration (A p) |
| passes per 1/60 s (defaults) | 48 | about 96 | about 48 | about 144 | about 240 | about 400 |
| stiffer or finer cloth | more substeps (auto) | more substeps (auto) | more substeps (auto) | more substeps (auto) | more substeps (auto) | stable; more iterations |

## References

1. J. Georgii and R. Westermann, **"Mass-Spring Systems on the GPU"**, *Simulation Modelling Practice and Theory* 13(8), 2005 ([PDF](https://cgvr.cs.uni-bremen.de/teaching/vr_literatur/Mass-Spring%20Systems%20on%20the%20GPU.pdf)): point-centric and edge-centric mass-spring systems on the GPU. See also J. Georgii, F. Echtler and R. Westermann, "Interactive Simulation of Deformable Bodies on GPUs", *Simulation and Visualization (SimVis)* 2005, pp. 247–258.
2. E. Hairer, C. Lubich and G. Wanner, **"Geometric numerical integration illustrated by the Störmer–Verlet method"**, *Acta Numerica* 12, 2003, pp. 399–450 ([doi:10.1017/S0962492902000144](https://doi.org/10.1017/S0962492902000144)): symplectic Euler and why it keeps oscillations from growing.
3. E. Hairer, S. P. Nørsett and G. Wanner, **Solving Ordinary Differential Equations I: Nonstiff Problems**, 2nd revised edition, Springer Series in Computational Mathematics 8, Springer, 1993 ([doi:10.1007/978-3-540-78862-1](https://doi.org/10.1007/978-3-540-78862-1)): Runge-Kutta methods (chapter II), the midpoint rule and the classic fourth-order method, and their regions of stability.
4. W. H. Press, S. A. Teukolsky, W. T. Vetterling and B. P. Flannery, **Numerical Recipes: The Art of Scientific Computing**, 3rd edition, Cambridge University Press, 2007, §17.1 "Runge-Kutta Method": the midpoint (second-order Runge-Kutta) and classic fourth-order formulas as the code writes them.
5. X. Provot, **"Deformation Constraints in a Mass-Spring Model to Describe Rigid Cloth Behavior"**, *Graphics Interface '95*, pp. 147–154 ([doi:10.20380/GI1995.17](https://doi.org/10.20380/GI1995.17)).
6. D. Baraff and A. Witkin, **"Large Steps in Cloth Simulation"**, SIGGRAPH 1998: why explicit methods need small steps for stiff cloth, and the implicit alternative ([[Implicit Euler]]).

_Last modified: 24 December 2026_
