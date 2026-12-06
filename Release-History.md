# Release History

## Since 0.1

* New demo **OpenCloth_PBD_SelfCollision**: particle-based self-collision with spatial hashing, built on the position based dynamics demo. See [[PBD Self-Collision]], including its limitation: a cloth that has already been pulled through itself stays tangled.
* New demo **OpenCloth_PBD_SelfCollision_CCD**: self-collision by continuous collision detection (vertex–triangle and edge–edge), with a fail-safe, so the cloth cannot pass through itself. Hanging cloth and falling ribbon scenes. See [[PBD Self-Collision with CCD]].
* CUDA demo: switching mode with Space carries the cloth state over, so every mode continues from where the previous one stopped.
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

Ideas that have been on the list, in no particular order:

* rigid impact zones and friction for the CCD self-collision demo
* untangling an already tangled cloth (Baraff et al. 2003, Volino et al. 2006)
* spatial hashing or kd-trees for fast neighbour search
* more collision primitives (spheres, boxes, convex hulls, meshes)
* hierarchical position based dynamics
* a single demo application with all methods
* a platform independent library
* soft bodies (tetrahedral and hexahedral FEM)
