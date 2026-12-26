Meshless finite elements in GLSL fragment shaders: **GPU Meshless FEM** (#81). This is Müller et al.'s point-based elasticity [1] on the soft body: each particle (a "phyxel") fits its deformation gradient to its nearest neighbours by moving least squares, with no mesh. The CPU method is [[Meshless FEM]]. It is the first GPU method in OpenCloth that is not on a grid, and it brings the piece the methods beyond the grid need: **index lists in textures**.

* **In the browser,** on a page of its own, `web/WebGLOpenClothGPUMeshless.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUMeshless.html)), and as the method **GPU Meshless FEM (GLSL)** of the web app ([30](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=30)). It uses `web/app/gpu_method.js` (`GpuMeshlessFem`; three.js render targets, GLSL ES 3.0).
* **In C++:** the demo `OpenCloth_MeshlessFEM_GLSL(GPGPU)` of `visual_studio_project\opencloth.sln` (`OpenCloth_MeshlessFEM_GLSL_GPGPU` with CMake), `demos/meshless_glsl/main.cpp`, which simulates the 0.1 demo's block of 10 × 5 × 5 phyxels. The same method is in the C++ app. It uses `demos/common/gpu_meshless.h` (OpenGL 3.3).

The shaders are in `shaders/meshless/` and `shaders/common/` (`lists.glsl`, `mesh_normals.frag`), written once for both apps. `opencloth::ListMeshlessFem` (`core/include/opencloth/list_meshless_fem.h`, and `ListMeshlessFem` in `web/app/core.js`) computes the same on the CPU, operation for operation.

## Index lists

On the grid a particle finds its neighbours by fixed offsets: texel (i ± 1, j), and so on. A point cloud or a tetrahedral mesh has no such rule. So a body that is not a grid is laid out row by row (`GpuCloth::CreateBody()`): particle i sits at texel (i mod w, i / w), with w = 16 here, and the last row is padded with pinned texels of mass 0. Whatever a particle needs to visit is a list:

| texture | at | x | y | z | w |
|---|---|---|---|---|---|
| heads | each particle's texel | its first item | its item count | | |
| items | item k at (k mod 256, k / 256) | an index | three numbers | | |

One list per particle, all of them one after another. A shader loops over its own particle's items (`shaders/common/lists.glsl`: `item_texel(k)`, `particle_texel(i, width)`). The C++ helper is `IndexLists` in `demos/common/gpu_cloth.h` and the web helper is `indexLists()` in `gpu_method.js`; both build the same two float textures, and an index stays exact in a float up to 2²⁴.

The rule that makes this work on a fragment-shader GPU: **nothing is ever added into another particle's texel.** A fragment writes only its own texel. Where a CPU method scatters (adds a force into each neighbour), the receiver gathers instead: it keeps a list of who would have pushed on it and sums the pushes itself.

## Meshless FEM with two lists

Each phyxel k has, from the rest shape (`opencloth::MeshlessFem::Init`), its ten nearest neighbours j and for each the moving least squares' vector d_j = A_k⁻¹ x_kj w_kj, plus its own d_k = −Σ d_j and its volume V_k. Two lists hold them:

* **neighbours(k):** the items (j, d_j). Phyxel k reads these to fit its deformation gradient.
* **holders(i):** the phyxels k that have i among their neighbours, items (k, d_i of k's fit), in increasing k. Particle i reads these to gather its forces.

A force evaluation is two passes:

```
1. meshless/stress.frag   each phyxel k:
                             J = I + Σ_neighbours (u_j − u_k) d_jᵀ         u = x − X
                             e = Jᵀ J − I,  σ = C e                       (isotropic: E, ν)
                             F_k = −2 V_k J σ − V_k k_v (det J − 1) cof J  (3 outputs: F's columns)
2. meshless/forces.frag   each particle i:
                             f = m g − (damping + α m) v + F_i d_i + Σ_holders F_k d_i(k) + the mouse
                             a = f / m                                     (0 if pinned)
```

The CPU method computes the same forces by scattering F_k d_j into each neighbour j. The sums are the same terms added in a different order, so the twin and `MeshlessFem` differ only by rounding: 10⁻¹⁴ m after 960 substeps.

## A substep

Leapfrog, as `MeshlessFem::Step`:

```
1, 2.  a0 at x
3.     meshless/move.frag       x' = x + h v + h²/2 a0
4, 5.  a1 at x'
6.     meshless/velocity.frag   v' = v + h/2 (a0 + a1); the obstacles (collision/respond.glsl)   (x, v: 2 outputs)
```

With the app's 16 substeps (or the stable number, found on the CPU by `MeshlessFem::Rates` when the material changes), a 1/60 s step is 96 passes plus the normals. The 0.1 demo's 10 substeps make 61.

## Normals for any mesh

The grid's normals come from the neighbours on the grid. A body's come from its surface triangles, which are another index list: each particle's triangles, with items (the next corner, the previous corner) so that the cross product faces outwards. `common/mesh_normals.frag` sums the area-weighted normals and normalises. Drawing is unchanged: the vertex shader already read vertex i from texel (i mod w, i / w), so the body's surface triangles are simply the index buffer.

## Checking

`OpenCloth_MeshlessFEM_GLSL_GPGPU --check N`, and `openclothApp.checkGpu(N, 'meshless')` in the browser's console (`openclothGpu.check(N)` on the GPU page), run N steps on the GPU and on `ListMeshlessFem` from the same start and print the largest distance between them. On the 0.1 demo's block: 1 µm after 1 step, 3 µm after 10, 4 µm after 60. A stiff block heavily damped by its 500 N s/m does not amplify float rounding as a swinging cloth does.

## What it is not (yet)

* No self-collision: GPU self-collision (#76) is built on the grid.
* The app runs it on the soft body only, as the CPU Meshless FEM: phyxels in a plane cannot fit a 3D deformation. The meshless cloth (#90, [[Meshless Cloth]]) is a different model, a Kirchhoff-Love shell with shape functions in the cloth's own plane.
* The soft body's tetrahedra use the same lists in GPU Corotated FEM: each particle's tetrahedra (see [[Corotated FEM on the GPU]]).

## References

1. M. Müller, R. Keiser, A. Nealen, M. Pauly, M. Gross and M. Alexa, **"Point Based Animation of Elastic, Plastic and Melting Objects"**, Symposium on Computer Animation 2004, pp. 141–151 ([doi:10.2312/SCA/SCA04/141-151](https://doi.org/10.2312/SCA/SCA04/141-151)): phyxels, moving least squares, the volume force, leapfrog.

_Last modified: 26 December 2026_
