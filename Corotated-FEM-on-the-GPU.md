Corotated linear finite elements in GLSL fragment shaders: **GPU Corotated FEM**, for cloth (#52) and, like the CPU method, for the soft body's tetrahedra (#81, [below](#the-soft-body-tetrahedra)). For cloth, Each triangle of the cloth is a linear membrane in plane stress whose rotation is taken out before its forces are computed, as Etzmuss, Keckeisen and Strasser proposed for cloth [1]. The step is implicit Euler, solved by conjugate gradients on the GPU, the method of Rodriguez-Navarro and Susin [2]. That is the paper GPU Implicit Euler already takes its solver from (see [[Implicit Euler on the GPU]]); GPU Implicit Euler uses springs, this method uses the paper's own finite elements. The CPU method is [[Corotated FEM]].

* **In the browser,** on a page of its own, `web/WebGLOpenClothGPUFEM.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUFEM.html)), and as the method **GPU Corotated FEM (GLSL)** of the web app ([29](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=29)). It uses `web/app/gpu_method.js` (`GpuCorotatedFem`; three.js render targets, GLSL ES 3.0).
* **The soft body** in the browser: `web/WebGLOpenClothGPUFEMTets.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUFEMTets.html)), or the web app's method 29 with the scene's body set to the soft body. In C++: the demo `OpenCloth_CorotatedFEMTets_GLSL(GPGPU)` (`OpenCloth_CorotatedFEMTets_GLSL_GPGPU` with CMake), `demos/fem_tets_glsl/main.cpp`, the 0.1 demo's beam; and the C++ app's method 29 with the soft body.
* **In C++:** the demo `OpenCloth_CorotatedFEM_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_CorotatedFEM_GLSL_GPGPU` with CMake): `demos/implicit_glsl/main.cpp` built with `OPENCLOTH_FEM` (or the implicit Euler demo with `--fem`), and the same method in the C++ app. It uses `demos/common/gpu_implicit.h` with `fem` (OpenGL 3.3).

The shaders are `shaders/fem/` and GPU Implicit Euler's `shaders/implicit_euler/` and `shaders/linear_algebra/`, written once for both apps. `opencloth::GridImplicitEuler` with `fem` (`core/include/opencloth/grid_implicit_euler.h`, and `GridImplicitEuler` in `web/app/core.js`) computes the same on the CPU, operation for operation.

## The model

As the CPU Corotated FEM's cloth [1, 3]. Each triangle t has, from its rest shape in its own plane, the shape functions' gradients b_i (from Dm⁻¹) and its area A. With the membrane's Lamé parameters (Young's modulus × thickness 1000 N/m, Poisson's ratio 0.3, plane stress), its stiffness blocks are 2 × 2:

```
K_ij = A (λ b_i b_jᵀ + μ b_j b_iᵀ + μ (b_i · b_j) I)
```

Linear elasticity alone would see a rotated triangle as deformed. So the triangle's rotation R comes out first: the nearest rotation of its deformation gradient F = Ds Dm⁻¹, a 3 × 2 matrix whose columns are the triangle's rest frame in the world. The force on its corner o is computed in that frame:

```
f_o = −R Σ_j K_oj (Rᵀ (x_j − x_0) − xr_j)        xr: the rest corners in the triangle's frame
```

A rigid motion costs nothing. For implicit Euler, the force's Jacobian is R K Rᵀ ("stiffness warping", Müller et al. 2002), with R held for the step and its own derivative left out, as both papers do. The bending springs of the grid (600 N/m, kd −2) carry the bending, as on the CPU. With mass damping α (0.5 /s) and stiffness damping β (0 s), the system is CorotatedFem's:

```
(M (1 + h α) + (h β + h²) K' − h D − h² J) v' = M v + h f − h D v
```

where K' = R K Rᵀ is the membranes' stiffness and D and J are the bending springs' and the mouse's damping and stiffness Jacobians.

## On the GPU

The matrix is never stored. GPU Implicit Euler's matrix-free product A w gathers each particle's 12 springs. Here it also gathers the particle's up to 6 triangles, one in each of the 8 groups of quad parity and triangle (`shaders/common/triangles.glsl`, as GPU SBD, PD and VBD find them). The stiffness blocks are rebuilt in the shader from the rest shape's textures, GPU PD's: each quad's two triangles' Dm⁻¹ and areas at its first corner. The rest corners xr are the columns of Dm, the inverse of Dm⁻¹. So a triangle needs only its rotation stored, and that changes once a step:

| texture | at texel k | x y z |
|---|---|---|
| rotation 00 | the quad whose first corner is k | column 0 of its triangle 0's R |
| rotation 01 | | column 1 of its triangle 0's R |
| rotation 10 | | column 0 of its triangle 1's R |
| rotation 11 | | column 1 of its triangle 1's R |

The four are one render target, written by one pass. The rotation's closed form, F's 2 × 2 FᵀF with its eigenvectors from one atan, is `shaders/common/rotation.glsl`, now shared with GPU PD (which projects onto the same rotation).

**One shader, two versions.** `implicit_euler/b.frag` and `multiply.frag` compiled with `#define FEM` add the membranes (`shaders/fem/membrane.glsl`): b.frag adds their forces to f, and multiply.frag adds (h β + h²) R Σ_j K_oj Rᵀ w_j and the factor 1 + h α on the mass. Without the define they are GPU Implicit Euler's and read no extra textures. Both versions skip springs whose ks and kd are 0, so with FEM only the bending springs are evaluated.

## A substep

```
1. fem/rotation.frag                each triangle's R from the positions now (4 outputs)
2. implicit_euler/b.frag (FEM)      b = M v + h f − h D v, the membranes' forces in f
3. implicit_euler/multiply.frag     u = A v; linear_algebra/cg_start.frag: x, r, p; r.r and b.b reduced
4. iterations × (multiply.frag (FEM), the four dot products reduced, cg_update.frag)
5. implicit_euler/integrate.frag    x' = x + h v', the obstacles
6. self-collision                   GPU Implicit Euler's, on the velocities (#76)                 if on
```

The conjugate gradients are GPU Implicit Euler's, unchanged: plain CG. The CPU method preconditions with each particle's diagonal block, but the GPU's product would need its own pass for that. With the defaults (4 substeps, tolerance 10⁻³), 50 iterations reach the tolerance on the CPU twin (relative residual 0.00093). There is no strain limiting: a membrane's stretch is its own stiffness's to resist.

## Passes

A substep is about 207 passes: the rotations, b, the first product, the start and its reduction (2), then 4 an iteration (the product, a reduction in 2 passes, the update), then the integration. A 1/60 s step with the defaults (4 substeps of 50 iterations) is about 830 passes. GPU Implicit Euler's 2 substeps with strain limiting are about 420.

## Checking

`OpenCloth_CorotatedFEM_GLSL_GPGPU --check N`, and `openclothApp.checkGpu(N, 'fem')` in the browser's console (`openclothGpu.check(N)` on the GPU page), run N steps on the GPU and on `GridImplicitEuler` with `fem` from the same start and print the largest distance between them.

| steps | 1 | 10 | 30 | 60 | 120 |
|---|---|---|---|---|---|
| GPU vs CPU twin | under 1 µm | 45 µm | 0.12 mm | 2.4 mm | 1.1 cm |

These match GPU Implicit Euler's (0.08 mm after 30 steps): float rounding, which the cloth's swinging and its slide over the ellipsoid amplify. The twin is also checked against the CPU method itself. With the conjugate gradients run to convergence (tolerance 10⁻⁷), one substep of the twin and of `opencloth::CorotatedFem` agree to 10⁻¹² m, and 30 substeps to 2·10⁻⁸ m: the same membranes and the same step.

## Compared with the CPU Corotated FEM and GPU Implicit Euler

| | Corotated FEM (CPU) | GPU Corotated FEM | GPU Implicit Euler |
|---|---|---|---|
| elasticity | corotated membranes + bending springs | the same | springs |
| mesh | any triangles (and tetrahedra) | the grid's triangles | the grid's springs |
| matrix | assembled blocks | none: gathered from 6 triangles a pass | none: gathered from 12 springs |
| solver | block-Jacobi preconditioned CG | plain CG, a fixed number of iterations | the same |
| strain limiting | no | no | yes |
| passes per 1/60 s (defaults) | — | about 830 | about 420 |

Unstructured meshes, the point of both papers, need neighbour lists in textures: the soft body below uses them.

## The soft body: tetrahedra

The same method on the soft body's tetrahedra (#81), the CPU Corotated FEM's beam [3, 4]. A tetrahedron has 4 corners, its rest Dm⁻¹ (3 × 3: Dm's columns are its rest edges from corner 0) and its volume V; the shape functions' gradients b₁, b₂, b₃ are Dm⁻¹'s rows and b₀ = −(b₁ + b₂ + b₃). With the solid's Lamé parameters (Young's modulus 30 kPa and Poisson's ratio 0.33 in the app, the 0.1 demo's 5 MPa in the demo) the blocks are 3 × 3, with the same formula:

```
K_oj = V (λ b_o b_jᵀ + μ b_j b_oᵀ + μ (b_o · b_j) I)
f_o  = −R Σ_j K_oj (Rᵀ (x_j − x_0) − (X_j − X_0))        X: the rest positions
```

R is the nearest rotation of F = Ds Dm⁻¹, now a full 3 × 3 polar decomposition. Since Σ_j K_oj = 0, subtracting corner 0 (x₀ and X₀) changes nothing but the rounding: it keeps the differences small in float. The step is the cloth's system without the bending springs, (M (1 + h α) + (h β + h²) K') v' = M v + h f − h D v, with the mouse's D and J.

**The body is not a grid.** It is laid out as GPU Meshless FEM's ([[Meshless FEM on the GPU]]): particle i at texel (i mod 16, i / 16). The tetrahedra are a texel each in the same way, in textures as wide as the particles':

| texture | at tetrahedron t's texel | x | y | z | w |
|---|---|---|---|---|---|
| tet | (t mod 16, t / 16) | corner 0 | corner 1 | corner 2 | corner 3 |
| dm0, dm1, dm2 | | Dm⁻¹'s column 0, 1, 2 | | | V (in dm0) |
| rot0, rot1, rot2 | | R's column 0, 1, 2 (written each step) | | | |
| rest | particle i's texel | X_i | | | |

and each particle's tetrahedra are an index list (`shaders/common/lists.glsl`), items (tet, corner), in increasing tet. A particle gathers what its tetrahedra push on it: nothing is added into another texel.

**The rotation.** `fem/tet_rotation.frag` runs on the tet-sized target: it fetches the 4 corners' positions, forms F = Ds Dm⁻¹ and writes R's three columns (3 outputs). `polar_rotation3` in `shaders/common/rotation.glsl` is `opencloth::PolarRotation` operation for operation: FᵀF's eigenvectors V by cyclic Jacobi rotations, U's first two columns by Gram-Schmidt from F V, the third their cross product (so det R = +1 even for an inverted tetrahedron), R = U Vᵀ. The Jacobi solver is `shaders/common/eigen.glsl`, moved out of GPU VBD's StVK (which uses it to make blocks positive semidefinite), so both include one copy.

**One shader, three versions.** `implicit_euler/b.frag` and `multiply.frag` compiled with `#define TETS` include `shaders/fem/tetrahedra.glsl` and drop the grid's springs. For each item of the particle's list, `tetrahedra()` fetches the tet's corners, Dm⁻¹, V and R, builds b, and sums K_oj u_j over the four corners with u_j = Rᵀ (x_j − x₀) − (X_j − X₀) for the force, or u_j = Rᵀ w_j for the product, then turns the sum back by R. b.frag adds the force to f; multiply.frag adds (h β + h²) times the product and puts 1 + h α on the mass. A particle with 20 tetrahedra reads about 20 × 11 texels a pass; nothing is stored but R. Bound textures: 13 in b.frag, under WebGL2's 16.

A step:

```
1. fem/tet_rotation.frag            each tetrahedron's R from the positions now (3 outputs, tet-sized)
2. implicit_euler/b.frag (TETS)     b = M v + h f − h D v
3. multiply.frag (TETS), cg_start   x, r, p; r.r and b.b reduced
4. iterations × (multiply.frag (TETS), the four dot products reduced, cg_update.frag)
5. implicit_euler/integrate.frag    x' = x + h v', the obstacles
```

then the normals from the surface triangles (`common/mesh_normals.frag`). With one step of 50 iterations it is about 207 passes a 1/60 s step. Plain CG converges in 50 iterations on the app's 30 kPa beam (relative residual about 10⁻⁸); on the demo's 5 MPa beam it stops at a residual of 0.02 to 0.05, which puts it under 6 µm from the converged step.

**Checking.** `OpenCloth_CorotatedFEMTets_GLSL_GPGPU --check N`, and `openclothApp.checkGpu(N, 'tets')` in the browser (it switches the scene to the soft body; `openclothGpu.check(N)` on the GPU page), compare the GPU with `opencloth::ListCorotatedFem` (`core/include/opencloth/list_corotated_fem.h`; `ListCorotatedFem` in `web/app/core.js`). On the demo's beam: 3 µm after 1 step, under 1 µm after 2 to 120 steps; the stiff, damped beam settles instead of amplifying rounding. The twin uses GPU Implicit Euler's conjugate gradients, now one CPU function shared by the twins (`opencloth::GpuConjugateGradients`). Run to convergence, it equals `opencloth::CorotatedFem`'s steps to 10⁻¹⁴ m after 30 steps with the mouse pulling (`test_corotated_fem`), in JavaScript to 6·10⁻⁸ m (the positions are float there).

No self-collision on the body yet, and no plasticity (the CPU method's is off by default too).

## References

1. O. Etzmuss, M. Keckeisen and W. Strasser, **"A Fast Finite Element Solution for Cloth Modelling"**, *11th Pacific Conference on Computer Graphics and Applications* (Pacific Graphics 2003), pp. 244–251: linear membranes with the rotation taken out, for cloth with implicit Euler.
2. J. Rodriguez-Navarro and A. Susin, **"Non structured meshes for Cloth GPU simulation using FEM"**, *3rd Workshop in Virtual Reality Interactions and Physical Simulation* (VRIPHYS 2006), pp. 1–7 ([doi:10.2312/PE/vriphys/vriphys06/001-007](https://doi.org/10.2312/PE/vriphys/vriphys06/001-007)): FEM cloth on the GPU, the GPU conjugate gradients.
3. M. Müller, J. Dorsey, L. McMillan, R. Jagnow and B. Cutler, **"Stable Real-Time Deformations"**, Symposium on Computer Animation 2002, pp. 49–54 ([doi:10.1145/545261.545269](https://doi.org/10.1145/545261.545269)): stiffness warping, R K Rᵀ for tetrahedra.
4. K. Erleben, J. Sporring, K. Henriksen and H. Dohlmann, **Physics-Based Animation**, Charles River Media 2005, chapter 10 (the finite element method): the corotated tetrahedra of the 0.1 demo OpenCloth_CoRotated_Linear_FEM.

_Last modified: 26 December 2026_
