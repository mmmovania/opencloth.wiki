## Since 0.1

* New demo **OpenCloth_PBD_SelfCollision**: particle-based self-collision with spatial hashing, built on the position based dynamics demo. See [[PBD Self-Collision]], including its limitation: a cloth that has already been pulled through itself stays tangled.
* New demo **OpenCloth_PBD_SelfCollision_CCD**: self-collision by continuous collision detection (vertex–triangle and edge–edge), with a fail-safe, so the cloth cannot pass through itself. Hanging cloth and falling ribbon scenes. See [[PBD Self-Collision with CCD]].
* CUDA demo: switching mode with Space carries the cloth state over, so every mode continues from where the previous one stopped.
* **Fabric weight in gsm:** every cloth demo takes its mass from `FABRIC_GSM` (200 g/m², medium cotton), spread over the particles as lumped masses (edges half, corners a quarter), with air damping per kg. The explicit demos take more substeps, since the light edge particles need smaller steps. See [[Units and Time Stepping]].
* Mouse dragging with a damped spring in every non-PBD demo, and with a mouse line in the PBD demos.
* **CMake build for Windows, Linux and macOS** next to the Visual Studio solution (`cmake -S . -B build`). The demos build with Visual Studio, MinGW, GCC and Clang; `common/portable.h` covers the few Windows functions they use. The GLSL shaders now also compile on strict drivers such as Mesa (`#version 130` for `gl_VertexID`, float literals). See [[Building and Running]].
* **CCD demo 1.8–2.8× faster** with a per-substep box test before the narrow phase, and a broad-phase debug view on **D**. See [[PBD Self-Collision with CCD]].
* **CCD demo scenes:** a turning cylinder hanging in a ribbon that twists into a rope, and a soft cloth on a rotating sphere (after Bridson et al. 2002), and a 50 m falling ribbon. The cylinder and sphere have Coulomb friction. See [[PBD Self-Collision with CCD]].
* **Core library** (`core/`, `opencloth_core`): the cloth data with no OpenGL, as a structure of arrays (positions, velocities, masses), with edges, triangles, bending triples, pinned particles and a rectangular-grid generator, plus a test run by `ctest`. The demos do not use it yet. See [`core/README.md`](https://github.com/mmmovania/opencloth/blob/master/core/README.md).
* **WebGL demos on three.js r187:** ES modules loaded from a CDN through an import map, split into `cloth.js` (simulation), `app.js` (scene, fixed time step, mouse dragging, controls panel) and one entry module per page. The cloth is a `PlaneGeometry` whose vertex buffer the simulation writes directly.
* Textured WebGL demo: the texture is loaded with CORS and is now 256×256, so it works when served from raw.githack.com.

## 0.1 (December 2026)

The first tagged release. Every demo was reviewed and corrected. Download it from the [releases page](https://github.com/mmmovania/opencloth/releases).

* **Real units** in all demos: gravity -9.81 m/s² applied as `gravity * mass`, 0.01 kg particles, stiffness in N/m. See [[Units and Time Stepping]].
* **Fixed 1/60 s time stepping** with an accumulator capped at 5 steps, and **substeps** for the explicit integrators.
* **Provot strain limiting** corrected: velocities are updated together with positions, Verlet corrects positions only, and the pinned corners take the full correction. A new GPU version runs in GLSL, CUDA and OpenCL. See [[Strain Limiting]].
* **Per-method fixes**
  * Implicit Euler: matrix-free conjugate gradient solve of the Baraff & Witkin system
  * IMEX: correct filter matrix, predictor and angular momentum corrector (see [[IMEX Integration]])
  * Position based dynamics: corrected triangle bending constraint, including the folded case
  * Co-rotated linear FEM: corrected stiffness warping and plasticity
  * Meshless FEM: corrected integration and retuned material parameters (Young's modulus 1.5·10⁶, density 1000)
  * Wind and WebGL: gravity and wind scaled correctly by mass
* **GPU Verlet demos**
  * fixed time stepping in every mode
  * one set of constants shared by the CPU, GLSL, CUDA and OpenCL backends
  * ellipsoid collision in all five modes of the CUDA demo
  * dragging points in every mode
  * no crash when dragging in GPU mode
* **Build**
  * x64 configurations for every project, with the executables written straight to `bin`
  * shared settings in `opencloth_common.props`
  * the CUDA demo builds with CUDA 11.8: the legacy cutil and oclUtils headers were replaced
  * the separate `OpenCloth_Implicit` project was removed, since `OpenCloth_ImplicitEuler` covers it
* **WebGL:** the integration was fixed (three.js `multiplyScalar` changes the vector in place)

## Earlier

Before moving to GitHub, the project was hosted on Google Code, where an IMEX implementation and the first GPU demos were added. A support group for discussion was set up on ResearchGate.

## Planned

See the [[Roadmap]].
