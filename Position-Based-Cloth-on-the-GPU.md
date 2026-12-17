Cloth simulated entirely in fragment shaders, after Simon Green's talk **"Stupid OpenGL Shader Tricks"** (NVIDIA, Game Developers Conference 2003). The talk runs Thomas Jakobsen's position-based Verlet ("Advanced Character Physics", GDC 2001) on the GPU: the particles are texels of float textures, and every step is a handful of full-screen passes.

OpenCloth has it in the browser and in C++, with the same algorithm and the same defaults:

* **In the browser,** on a page of its own: **GPU PBD (GLSL)**, `web/WebGLOpenClothGPU.html` ([open it live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPU.html)); and as the method **GPU PBD (GLSL)** of the [[OpenCloth App]] in WebGL ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=10)), next to the CPU methods. Both use the same solver, `web/app/gpu_method.js` (three.js render targets, GLSL ES 3.0).
* **In C++:** the demo `demos/pbd_glsl`, the project `OpenCloth_PBD_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_PBD_GLSL_GPGPU` with CMake), OpenGL 3.3; and the method **GPU PBD (GLSL)** of the C++ [[OpenCloth App]]. Both use `demos/common/gpu_cloth.h`.

`opencloth::JacobiVerlet` (`core/include/opencloth/jacobi_verlet.h`, and `JacobiVerlet` in `web/app/core.js`) computes the same on the CPU, operation for operation, so that the GPU can be checked against it.

## The algorithm

Each particle is one texel of an RGBA float texture: particle `j * side + i` is texel `(i, j)` of a `side × side` texture (21 × 21 for the default cloth). A fragment shader can only write its own texel, so every pass reads one texture and writes another, and the textures are swapped afterwards (ping-pong). Three position textures take turns as the previous, the current and the next positions. A small texture marks the pinned particles, as the talk's "future work" slide (28) suggests for particle weights.

A step of `h` seconds:

1. **Integrate.** Verlet without a velocity: `x' = x + damping (x − x_prev) + g h²`. The talk's slides 20 and 22 have exactly this, with damping 0.99. A pinned particle stays, or follows the mouse while it is dragged.
2. **Constraints**, `iterations` passes. Each free particle looks at its neighbours on the grid: 4 structural (left, right, up, down; the talk's set), 4 shear (diagonal) and 4 bending (two apart), each kind with its own stiffness `k`. A neighbour at distance `l` with rest length `r` gives the correction `k (l − r)/l · (x_j − x_i)`, halved because the neighbour moves too (not halved when it is pinned). The dragged particle also gets `k_mouse (target − x)`. The particle moves by the mean of its corrections times a relaxation `ω`. Then the ground and the ellipsoid push it out, as the talk's floor and sphere constraints do (slides 23 and 24) (the ellipsoid is a sphere in its own space).
3. **Normals**, one pass: the cross product of the differences to the neighbours on both sides (slide 21, "partial differences").
4. **Drawing.** The talk copied the texture into a vertex array with NVIDIA's `NV_pixel_data_range` (slide 27). Today the vertex shader reads its position and normal from the textures itself (`texelFetch`), so the positions never go back to the CPU. They come back only to pick a particle with the mouse.

The default step is 1/60 s in 4 substeps of 20 constraint passes: about 90 passes a frame on a 21 × 21 texture.

## Jacobi, not Gauss-Seidel

The CPU [[Verlet and PBD]] solver projects one constraint after another, each seeing the positions the previous one moved (Gauss-Seidel). A fragment shader cannot: every particle is updated from the positions of the last pass (Jacobi). Jacobi converges more slowly and, with every particle summing up to 12 corrections, overshoots if they are added up; so each particle takes the mean of its corrections, times `ω` between 1 and 2 (after Macklin et al., "Unified Particle Physics for Real-Time Applications", 2014). The cloth therefore needs more passes than PBD on the CPU for the same stiffness. On the default cloth, after the stability test's 10 s with a drag:

| substeps × passes | most stretched structural edge | mean stretch |
|---|---|---|
| 1 × 20 | 31.6 % | 1.6 % |
| 2 × 20 | 9.3 % | 0.5 % |
| 4 × 20 (default) | 2.4 % | 0.2 % |

The most stretched edges are at the pinned corners, which carry the cloth's weight.

## Compared with Verlet on the GPU

`OpenCloth_Verlet_GLSL(GPGPU)` ([[Verlet Integration on the GPU]]) also keeps the particles in textures and updates them in fragment shaders, but it computes something else:

| | Verlet GLSL demo | This method (GDC 2003) |
|---|---|---|
| Physics | mass-spring forces from 12 neighbours (`ks`, `kd`), gravity, air drag, mouse spring | position-based: distance constraints move the positions; no forces |
| Integration | `x' = 2x − x_last + (f/m) dt²` | `x' = x + damping (x − x_prev) + g dt²` |
| Mass | lumped masses: the fabric weight matters | none: the fabric weight has no effect |
| Stiffness | physical (N/m); stiff springs need small steps | unconditionally stable; depends on the passes and a 0 to 1 factor |
| Passes per step | Verlet, plus Provot strain limiting | integrate, `iterations` constraint passes, normals |
| Collisions | in the Verlet pass, the velocity set to zero | in every constraint pass, positions only; the velocity follows |

The first is the mass-spring Verlet method on the GPU; this one is a Jacobi version of [[Verlet and PBD|PBD]] on the GPU.

## Checking the GPU

The GPU computes in float, the CPU version in double. Both runs start from the same cloth and take the same steps:

* in the browser's console on the web app: `openclothApp.checkGpu(300)`, or on `WebGLOpenClothGPU.html`: `openclothGpu.check(300)` (both restart the simulation)
* in C++: `OpenCloth_PBD_GLSL_GPGPU --check 300` (exit code 1 above 5 cm)

They agree to about a millimetre before the cloth reaches the ellipsoid and after it has settled; while it slides over the ellipsoid, contact amplifies the rounding and they drift up to a few centimetres apart. Both stability tests (`core/tests/test_stability.cpp` and `web/app/test_stability.mjs`) run the CPU version: no NaNs, no particle in the ellipsoid or under the ground, bounded energy, and the cloth settles.

## References

* Simon Green, **"Stupid OpenGL Shader Tricks"**, NVIDIA, Game Developers Conference 2003. The cloth simulation part: Verlet integration in float textures, the 4-pass algorithm (integrate, constraints, normals, render), and the integration and constraint shaders this method follows.
* Thomas Jakobsen, **"Advanced Character Physics"**, Game Developers Conference 2001. Verlet integration with constraints by relaxation.
* Miles Macklin, Matthias Müller, Nuttapong Chentanez, Tae-Yong Kim, **"Unified Particle Physics for Real-Time Applications"**, ACM Transactions on Graphics (SIGGRAPH) 2014. Averaging the Jacobi corrections with a relaxation factor.

_Last modified: 17 December 2026_
