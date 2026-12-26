Augmented vertex block descent in GLSL fragment shaders: **GPU AVBD** (#79). Augmented VBD [1] adds an augmented Lagrangian to vertex block descent [2]: each constraint gets a penalty stiffness k and a Lagrange multiplier λ, so that constraints can be hard (infinitely stiff) without making the steps unstable, very stiff springs converge, and contacts are hard with Coulomb friction. The CPU method is [[Augmented Vertex Block Descent]]; GPU AVBD is GPU VBD's passes (see [[VBD on the GPU]]) with this state kept in textures.

* **In the browser,** on a page of its own, `web/WebGLOpenClothGPUAVBD.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUAVBD.html)), and as the method **GPU AVBD (GLSL)** of the web app ([28](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=28)). It uses `web/app/gpu_method.js` (`GpuAvbd`; three.js render targets, GLSL ES 3.0).
* **In C++:** the demo `OpenCloth_AVBD_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_AVBD_GLSL_GPGPU` with CMake): `demos/vbd_glsl/main.cpp` built with `OPENCLOTH_AVBD` (or the VBD demo with `--avbd`), and the same method in the C++ app. It uses `demos/common/gpu_vbd.h` with `augmented` (OpenGL 3.3).

The shaders are in `shaders/vbd/`, shared with GPU VBD and written once for both apps. `opencloth::GridVbd` with `augmented` (`core/include/opencloth/grid_vbd.h`, and `GridVbd` in `web/app/core.js`) computes the same on the CPU, operation for operation.

## The constraints

As the CPU AVBD's (`VbdSolver` with `augmented`):

* **hard springs** (the structural and shear springs, "inextensible", the default): C = l − rest − α C_start ≤ 0, an inequality, so λ ≥ 0 and the spring only pulls. The cloth cannot stretch but buckles freely. The particle's terms are the gradient (k C + λ) n and the Hessian block k n nᵀ plus the geometric term |k C + λ| / l, each column of (I − n nᵀ) replaced by its norm on the diagonal (the paper's eq. 17). A slack spring contributes nothing.
* **ramped springs** (the bending springs; the structural and shear ones too when "inextensible" is off; with StVK, the bending springs next to the triangles): a finite spring whose stiffness starts at k_start m / h² and ramps up to its ks (eq. 16), with its Rayleigh damping.
* **hard contacts:** C = n · (x − target) − α C_start ≥ 0, λ_n ≤ 0 pushing out, and Coulomb friction as a constraint on the sliding u with |λ_t| ≤ μ |λ_n| (the friction cone). While sliding, the force sits on the cone and its Hessian takes the secant stiffness |λ_t| / |u| (eq. 14). A particle on a slope gentler than its friction angle holds still, with no creep.

Each substep starts warm (eq. 19): a hard spring's λ = α γ λ, k = max(γ k, k_start m / h²) (up to k_max), its error at the start C_start; a contact that touched the same particle in the last substep keeps its state times γ (γ alone: it has no error from before the step to leave), a new one starts at k_start m / h². After each iteration, the dual step: λ = k C + λ (clamped to its sign, the friction to the cone), and k += β |C| while the constraint is active (up to k_max; a ramped spring up to its ks). The parameters are the CPU AVBD's: α 0.9, β 10, γ 0.99, k_start 1, k_max 10⁹.

## Data layout

Each spring belongs to the particle at its start: its 6 slots are the springs to (1, 0), (0, 1) (structural), (1, 1), (1, −1) (shear), (2, 0) and (0, 2) (bending). A particle reads one of its own springs in its own texel and one of its neighbour's in the neighbour's (`kSlotOf` and `kOwnedBy` in `shaders/vbd/avbd.glsl`). The state is six textures, in two sets that take turns (a pass reads one set and writes the other):

| texture | x | y | z | w |
|---|---|---|---|---|
| spring 0 | λ, slot 0 (N) | λ, slot 1 | λ, slot 2 | λ, slot 3 |
| spring 1 | k, slot 0 (N/m) | k, slot 1 | k, slot 2 | k, slot 3 |
| spring 2 | k, slot 4 | k, slot 5 | | |
| spring 3 | C_start, slot 0 (m) | C_start, slot 1 | C_start, slot 2 | C_start, slot 3 |
| contact 0 | k_n (0: no contact) | λ_n | k_t | C_start |
| contact 1 | λ_t | | | |

The bending springs are never hard, so their λ and C_start are always 0 and are not stored. The four spring textures are one render target and the two contact textures another: three.js draws a pass into one render target, and WebGL 2 promises at least 4 outputs a pass.

## A substep

```
1. pbd/integrate.frag         y = x + (h / h_last)(x − x_prev) + h² g, the initial guess
2. vbd/contacts.frag          each particle's contact at y
3. vbd/avbd_springs.frag      warm: the springs' state          (one pass each, 4 and 2 outputs)
   vbd/avbd_contacts.frag     warm: the contacts' state
4. iterations ×
     5 × vbd/solve.frag (AVBD)  one colour's Newton steps, with the hard and ramped springs and hard contacts
     vbd/avbd_springs.frag      the dual step
     vbd/avbd_contacts.frag     the dual step
5. vbd/solve.frag             of no colour: every particle pushed out of the obstacles
6. self-collision             GPU PBD's, on the positions (#76)                     if on
```

**Two versions of one solve shader.** `vbd/solve.frag` compiled with `#define AVBD` (C++ inserts it after the `#version` line, the web app puts it in front of the source) reads the six state textures and has the AVBD terms; without it, it is GPU VBD's with the penalty contacts and the obstacles. A fragment shader may read 16 textures in WebGL 2 (the least it promises): the solve reads 10 (positions, start, y, pins, the contact at y, the triangles' rest shape) and the state 6, and the obstacles would add a 17th (the funnel's distance field, a 3D texture, which the C++ app keeps on unit 15). So the AVBD solve leaves the obstacles out, and the push out at the end is a pass of the VBD solve of no colour. That is also what the CPU AVBD does: the dual step after the last iteration sees the positions before they are pushed out.

## Passes

With the defaults (20 substeps of 2 iterations), a substep is 19 passes: y, the contacts, 2 warm starts, 2 × (5 solves + 2 dual steps), the push out. A 1/60 s step is 380 passes, plus the self-collision when it is on (GPU VBD: 120).

## Checking the GPU against the CPU

`OpenCloth_AVBD_GLSL_GPGPU --check N` (`--soft` for ramped structural and shear springs, `--stvk` for StVK), and `openclothApp.checkGpu(N, 'avbd')` in the browser's console (`openclothGpu.check(N)` on the GPU page), run N steps on the GPU and on `GridVbd` with `augmented` from the same start and print the largest distance between them. A substep agrees within 1 µm, also with the cloth resting on the ellipsoid (the contacts and friction active). Over many substeps the two drift apart as float Verlet does, the more the more substeps: 29 µm after one step of 20 substeps, the same as GPU VBD with 20 substeps; at the same substeps GPU AVBD and GPU VBD drift alike.

## Compared with the CPU AVBD and GPU VBD

| | AVBD (CPU) | GPU AVBD | GPU VBD |
|---|---|---|---|
| order | greedy colours | (i + 2j) mod 5 | (i + 2j) mod 5 |
| springs | hard structural and shear, ramped bending | the same | finite, VBD's ks |
| contacts | hard, the friction cone | the same | penalties, smoothed friction |
| state | per spring and contact, on the CPU | in textures, two sets in turn | none |
| initial guess | adaptive | y | y |
| passes per 1/60 s (defaults) | — | 380 | 120 |

## References

1. C. Giles, E. Diaz and C. Yuksel, **"Augmented Vertex Block Descent"**, *ACM Transactions on Graphics* 44(4) (SIGGRAPH 2025), article 90 ([doi:10.1145/3731195](https://doi.org/10.1145/3731195)): the augmented Lagrangian on VBD, hard constraints, the stiffness ramp, the friction cone, the warm start.
2. A. H. Chen, Z. Liu, Y. Yang and C. Yuksel, **"Vertex Block Descent"**, *ACM Transactions on Graphics* 43(4) (SIGGRAPH 2024), article 116 ([doi:10.1145/3658179](https://doi.org/10.1145/3658179)): the method it extends.

_Last modified: 26 December 2026_
