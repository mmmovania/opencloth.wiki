The mass-spring cloth of the 0.1 demos `OpenCloth_ExplicitEuler` and `OpenCloth_SemiImplicit` in GLSL fragment shaders: **GPU Explicit Euler** and **GPU Semi-implicit Euler** (#77). Every particle sums the forces of its own springs and moves on its own, the point-centric layout of Georgii and Westermann [1], so a pass needs no scatter. The two methods differ in one line: explicit (forward) Euler moves a particle with its old velocity, semi-implicit (symplectic) Euler with its new one [2].

* **In the browser,** on pages of their own: `web/WebGLOpenClothGPUExplicit.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUExplicit.html)) and `web/WebGLOpenClothGPUSemiImplicit.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUSemiImplicit.html)); and as the methods **GPU Explicit Euler (GLSL)** and **GPU Semi-implicit Euler (GLSL)** of the web app ([18](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=18), [19](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=19)). They use `web/app/gpu_method.js` (three.js render targets, GLSL ES 3.0).
* **In C++:** the demos `OpenCloth_ExplicitEuler_GLSL(GPGPU)` and `OpenCloth_SemiImplicit_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_ExplicitEuler_GLSL_GPGPU` and `OpenCloth_SemiImplicit_GLSL_GPGPU` with CMake), one source, `demos/explicit_glsl/main.cpp`, the second built with `OPENCLOTH_SEMI_IMPLICIT`; and the same methods of the C++ app. They use `demos/common/gpu_explicit.h` (OpenGL 3.3).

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

## Strain limiting

After the step, Provot's strain limiting [3] in Jacobi passes (`shaders/implicit_euler/strain_limit.frag`, the passes of GPU Implicit Euler): each structural and shear spring longer than 110 % of its rest length gives each of its free ends half the excess (all of it if the other end is pinned), each particle moves by the mean over its stretched springs, and its velocity changes by that correction over `h`, as `opencloth::LimitStrain` changes it. The CPU methods sweep the springs once, one after another; a fragment can only move its own particle, so the GPU takes one Jacobi pass per substep by default ("strain passes" sets more).

## Substeps

Explicit methods are stable only below a step. The springs' damping `kd` is per spring, so per kilogram it grows as the particles get lighter, and the stiffest mode of the cloth needs ever smaller steps. As the CPU methods do, **auto substeps** raises the substeps to the stable step for the springs' rates (`opencloth::ExplicitStableStep`, `SemiImplicitStableStep`, with a 5 % margin): the defaults are 48 substeps for explicit Euler (kd −1 N s/m) and 24 for semi-implicit Euler (kd −0.25), which keeps an undamped spring from growing up to `h ω = 2` and so needs about half the substeps. A substep is two passes, so a 1/60 s step is about 96 passes for explicit Euler and 48 for semi-implicit Euler at the defaults, and a normals pass for drawing.

## Checking the GPU against the CPU

`OpenCloth_ExplicitEuler_GLSL_GPGPU --check N` and `OpenCloth_SemiImplicit_GLSL_GPGPU --check N`, and `openclothApp.checkGpu(N, 'explicit')` or `checkGpu(N, 'semi')` in the browser's console (`openclothGpu.check(N)` on the GPU pages), run N steps on the GPU and on `GridExplicitEuler` from the same start and print the largest distance between them. The GPU computes in float, the CPU in double; as for the other GPU methods, the distance grows once the cloth slides over the ellipsoid, where rounding is amplified.

## Compared with the others

| | GPU Mass Spring Verlet | GPU Explicit Euler | GPU Semi-implicit Euler | GPU Implicit Euler |
|---|---|---|---|---|
| state | positions, previous positions | positions, velocities | positions, velocities | positions, velocities |
| time integration | position Verlet | forward Euler | symplectic Euler | backward Euler, conjugate gradients |
| passes per 1/60 s (defaults) | 48 | about 96 | about 48 | about 400 |
| stiffer or finer cloth | more substeps (auto) | more substeps (auto) | more substeps (auto) | stable; more iterations |

## References

1. J. Georgii and R. Westermann, **"Mass-Spring Systems on the GPU"**, *Simulation Modelling Practice and Theory* 13(8), 2005 ([PDF](https://cgvr.cs.uni-bremen.de/teaching/vr_literatur/Mass-Spring%20Systems%20on%20the%20GPU.pdf)): point-centric and edge-centric mass-spring systems on the GPU. See also J. Georgii, F. Echtler and R. Westermann, "Interactive Simulation of Deformable Bodies on GPUs", *Simulation and Visualization (SimVis)* 2005, pp. 247–258.
2. E. Hairer, C. Lubich and G. Wanner, **"Geometric numerical integration illustrated by the Störmer–Verlet method"**, *Acta Numerica* 12, 2003, pp. 399–450 ([doi:10.1017/S0962492902000144](https://doi.org/10.1017/S0962492902000144)): symplectic Euler and why it keeps oscillations from growing.
3. X. Provot, **"Deformation Constraints in a Mass-Spring Model to Describe Rigid Cloth Behavior"**, *Graphics Interface '95*, pp. 147–154 ([doi:10.20380/GI1995.17](https://doi.org/10.20380/GI1995.17)).
4. D. Baraff and A. Witkin, **"Large Steps in Cloth Simulation"**, SIGGRAPH 1998: why explicit methods need small steps for stiff cloth, and the implicit alternative ([[Implicit Euler]]).

_Last modified: 24 December 2026_
