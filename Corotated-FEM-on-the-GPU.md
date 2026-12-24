Corotated linear finite elements for cloth in GLSL fragment shaders: **GPU Corotated FEM** (#52). Each triangle of the cloth is a linear membrane in plane stress whose rotation is taken out before its forces are computed, as Etzmuss, Keckeisen and Strasser proposed for cloth [1]. The step is implicit Euler, solved by conjugate gradients on the GPU, the method of Rodriguez-Navarro and Susin [2]. That is the paper GPU Implicit Euler already takes its solver from (see [[Implicit Euler on the GPU]]); GPU Implicit Euler uses springs, this method uses the paper's own finite elements. The CPU method is [[Corotated FEM]].

* **In the browser,** on a page of its own, `web/WebGLOpenClothGPUFEM.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUFEM.html)), and as the method **GPU Corotated FEM (GLSL)** of the web app ([28](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=28)). It uses `web/app/gpu_method.js` (`GpuCorotatedFem`; three.js render targets, GLSL ES 3.0).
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

Unstructured meshes, the point of both papers, need neighbour lists in textures. They come with #81 (index textures).

## References

1. O. Etzmuss, M. Keckeisen and W. Strasser, **"A Fast Finite Element Solution for Cloth Modelling"**, *11th Pacific Conference on Computer Graphics and Applications* (Pacific Graphics 2003), pp. 244–251: linear membranes with the rotation taken out, for cloth with implicit Euler.
2. J. Rodriguez-Navarro and A. Susin, **"Non structured meshes for Cloth GPU simulation using FEM"**, *3rd Workshop in Virtual Reality Interactions and Physical Simulation* (VRIPHYS 2006), pp. 1–7 ([doi:10.2312/PE/vriphys/vriphys06/001-007](https://doi.org/10.2312/PE/vriphys/vriphys06/001-007)): FEM cloth on the GPU, the GPU conjugate gradients.
3. M. Müller, J. Dorsey, L. McMillan, R. Jagnow and B. Cutler, **"Stable Real-Time Deformations"**, Symposium on Computer Animation 2002, pp. 49–54: stiffness warping.

_Last modified: 24 December 2026_
