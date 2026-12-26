A meshless method for the cloth itself: **Meshless Cloth** (#90), after Yuan, Chen and Gagalowicz [1, 2]. The cloth is a Kirchhoff-Love thin shell. Its displacement is interpolated by radial basis functions in the cloth's own parameter plane, so it needs no mesh. Membrane and bending come from the same continuum, and the shell is corotated by each node's rotation and stepped by implicit Euler.

* **In both apps,** method 15, **Meshless Cloth** ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?method=15)). It runs in the 0.1 scene and the contact scenes, with the shared collision pass.
* **Demo:** `OpenCloth_Demo_meshless_cloth` (`demos/meshless_cloth/main.cpp`), the demos' cloth falling onto the ellipsoid. Space turns corotation on or off, B cycles the thickness (0.1, 1 or 5 mm), R restarts.
* **Code:** `opencloth::MeshlessCloth` (`core/include/opencloth/meshless_cloth.h`), and `MeshlessCloth` in `web/app/core.js`.

## Why another meshless method

[[Meshless FEM]] (Müller et al. 2004) fits a 3 × 3 deformation gradient to each particle's neighbours by moving least squares. For points in a plane its moment matrix has rank 2, so it cannot simulate a flat cloth, and the app shows it on the soft body only. The meshless cloth avoids this by putting the shape functions in the cloth's 2D parameter space ξ = (u, v): the warp and weft of its pattern. Here that is the rest grid's columns and rows times the spacing. The shell's mid-surface is

```
x(ξ) = Σ_J Φ_J(ξ) x_J
```

and its tangents and curvatures are derivatives of x in ξ. The shape functions are fixed for the whole run, so they are computed once.

## Shape functions

The papers use radial basis functions augmented by a polynomial, quadratic or higher [2]. These have the delta property (Φ_J(ξ_I) = δ_IJ), unlike moving least squares, and smooth second derivatives, which Kirchhoff-Love bending needs. For a point ξ and its support nodes J (n of them):

```
Φᵀ(ξ) = [rᵀ(ξ)  pᵀ(ξ)] G,    G = | R₀   P₀ |⁻¹
                                 | P₀ᵀ  0  |
r_J(ξ) = R(|ξ − ξ_J|),  R₀_IJ = R(|ξ_I − ξ_J|),  p = (1, u, v, u², u v, v²),  P₀ its rows at the nodes
```

The papers leave the kernel, its parameter and the support open, so OpenCloth chooses them:

* **Kernel:** the multiquadric R(r) = √(r² + c²), with c one spacing.
* **Support:** every node within 2.5 spacings, which is 21 inside the cloth. Near the edges the radius grows until a node has at least 10.

First and second derivatives come from the same G, applied to r's and p's derivatives. The constraint rows make the shape functions reproduce every quadratic exactly, together with its derivatives. That is the approximation's patch test, and `test_meshless_cloth` checks it to 10⁻¹⁴. It also checks the delta property.

## The shell

The strains are Cirak, Ortiz and Schröder's linear Kirchhoff-Love strains [3], which the papers' membrane and bending matrices follow [2]. From the rest surface's tangents a₁ = x,₁ and a₂ = x,₂, its normal a₃ and its second derivatives a_αβ = x,αβ, with j = |a₁ × a₂|:

```
membrane  α_αβ = ½ (a_α · u,β + u,α · a_β)
bending   β_αβ = u,αβ · a₃ + (u,₁ · (a₂ × a_αβ) + u,₂ · (a_αβ × a₁)) / j − (a_αβ · a₃)(u,₁ · (a₂ × a₃) + u,₂ · (a₃ × a₁)) / j
```

The material is isotropic plane stress in the surface's own metric (a^αβ is the inverse of a_α · a_β):

```
H^αβγδ = ν a^αβ a^γδ + ½ (1 − ν)(a^αγ a^βδ + a^αδ a^βγ)
D_m = E t / (1 − ν²)          (membrane)
D_b = E t³ / (12 (1 − ν²))    (bending)
```

In the app, E t is 1000 N/m, the same membrane as the Corotated FEM cloth, with ν = 0.3 (the papers' ν). The thickness t, 1 mm by default, sets the bending stiffness: with E t fixed, D_b grows as t². The papers' own example uses E = 10000 N/m [2]. Bending is part of the continuum here, not a separate angle term.

## Stiffness: MLPG on each node's cell

The papers integrate the weak form over each node's local sub-domain [1, 2]. Here node I's sub-domain is its grid cell, the square of one spacing around it clipped to the cloth, so the cells tile the cloth exactly once. Each cell is integrated with 3 × 3 Gauss points and the shape functions of I's support:

```
K_JK = Σ_cells Σ_points w j (B_m^Jᵀ D_m H B_m^K + B_b^Jᵀ D_b H B_b^K)     (3 × 3 blocks, J, K in the cell's support)
```

Each point's strain–displacement rows B come from the formulas above with Φ's derivatives. K is assembled once, in the rest frame.

## Large deformation

As the papers do, each node gets a rotation: the polar decomposition of its deformation gradient F_I = [a₁ a₂ a₃] [ā₁ ā₂ ā₃]⁻¹, measured at the node now and at rest. It is found by Higham's iteration R ← (R + R⁻ᵀ)/2 from R = F [2]. The rotation turns that node's cell, the way a corotated finite element is turned by its own rotation [4]:

```
f_J = −Σ_cells I R_I Σ_K K^I_JK (R_Iᵀ (x_K − x_I) − (X_K − X_I))
```

Like a finite element, a cell takes the rotation out of the displacement of its own nodes, so a rigid motion makes no force. That is checked to 10⁻¹².

The step is the CPU Corotated FEM's implicit Euler (see [[Corotated FEM]]):

```
(M (1 + h α) + (h β + h²) R K Rᵀ − h D − h² J) v' = M v + h f − h D v
```

R K Rᵀ is the sum of the cells' R_I K^I R_Iᵀ: symmetric and positive semidefinite. It is solved by block-Jacobi preconditioned conjugate gradients rather than the papers' direct solver. D and J are the mouse's damping and stiffness Jacobians. α is the mass damping (0.5 /s) and β the stiffness damping. The block matrix and its PCG are `opencloth/block_sparse.h`, shared with Corotated FEM.

The papers write their equation of motion with one rotation per node and a nodal relation, which reads as Müller et al.'s per-vertex stiffness warping, f_I = −R_I Σ_J K_IJ (R_Iᵀ x_J − X_J) [4]. OpenCloth tried that first, with K assembled over the whole cloth. It blew up within half a second on the hanging cloth: per-vertex warping is not the gradient of an energy, and its ghost forces fed the swinging. Turning each node's cell by the node's rotation keeps the papers' rotation per node and its polar decomposition, but makes each cell a corotated element. That conserves momentum, and it is stable.

## Checking

`test_meshless_cloth`:

| check | result |
|---|---|
| the shape functions reproduce a quadratic, its gradient, its second derivatives | off by 2·10⁻¹⁶, 3·10⁻¹⁵, 4·10⁻¹⁴ |
| a rigid motion (turned 40° and moved) | forces 7·10⁻¹³ of a 1 % stretch's |
| a uniform 1 % stretch | the forces sum to 3·10⁻¹⁵ N; the interior's are 4 % of the boundary's (the quadrature of non-polynomial shape functions) |
| a strip 1 m × 0.2 m clamped at one end under its weight (ν = 0) | tip 10.80 mm, against a plate strip's q L⁴ / (8 D) = 11.19 mm (3.5 %) |
| the demos' cloth hanging from two corners for 5 s | stable, at most 47 CG iterations |

The JavaScript port (`core.MeshlessCloth`) stays within 25 µm of the C++ after 60 steps; the difference comes from its float positions.

## Cost

A node's cell couples its 21 support nodes, so a row of R K Rᵀ has about 80 blocks. Each step rotates every cell's 21 × 21 blocks into the matrix. On the 21 × 21 cloth that takes about 8 ms a step in C++ and about 23 ms in the browser. In the contact scenes, with 16 substeps and the collision pass, it is the slowest of the implicit methods. Profiling (#89) can make it cheaper, for example by keeping the cells' blocks in float.

## Not (yet)

* The papers' shape-function collision detection (inside or outside from the moment matrix's determinant, after Li et al. 2001). The shared collision pass handles contacts instead.
* Sewing patterns and boundaries [1]. The cloth is one rectangle per layer.
* A GPU version is next: the support and cell lists as index textures, as in [[Meshless FEM on the GPU]].

## References

1. W. Yuan, Y. Chen and A. Gagalowicz, **"Meshless Virtual Cloth"**, *Computer Vision/Computer Graphics Collaboration Techniques* (MIRAGE 2009), LNCS 5496, Springer 2009, pp. 308–320 ([doi:10.1007/978-3-642-01811-4_28](https://doi.org/10.1007/978-3-642-01811-4_28)).
2. W. Yuan, Y. Chen, A. Gagalowicz and K. Liu, **"Application of Meshless Local Petrov-Galerkin (MLPG) Method in Cloth Simulation"**, *Computer Modeling in Engineering & Sciences* 35(2), 2008, pp. 133–156 ([doi:10.3970/cmes.2008.035.133](https://doi.org/10.3970/cmes.2008.035.133), open access): the shape functions, the Kirchhoff-Love strains, the local weak form, Higham's iteration and the corotated equation of motion.
3. F. Cirak, M. Ortiz and P. Schröder, **"Subdivision surfaces: a new paradigm for thin-shell finite-element analysis"**, *International Journal for Numerical Methods in Engineering* 47(12), 2000, pp. 2039–2072: the linear Kirchhoff-Love membrane and bending strains.
4. M. Müller, J. Dorsey, L. McMillan, R. Jagnow and B. Cutler, **"Stable Real-Time Deformations"**, Symposium on Computer Animation 2002, pp. 49–54: stiffness warping.

_Last modified: 26 December 2026_
