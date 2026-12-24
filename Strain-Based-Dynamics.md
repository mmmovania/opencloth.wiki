Strain based dynamics (SBD) is position based dynamics on the strain tensor. PBD keeps each edge at its rest length, so it can only control stretch along the edges of the mesh. SBD constrains each element's strain in the material's own directions instead: a cloth's warp and weft, and the shear between them. Since 0.45 it is in the core as `opencloth::SbdSolver` (`core/include/opencloth/sbd.h`, #61), in `demos/sbd`, and in both [[OpenCloth App]]s as "SBD", for the cloth's triangles and the soft body's tetrahedra.

It follows Müller, Chentanez, Kim and Macklin, "Strain Based Dynamics" (SCA 2014), and the author's chapter "Simulating Soft Bodies Using Strain Based Dynamics" in *Game Engine Gems 3* (2016), whose constraint code it follows (the first forms of the constraints below are that code's).

![The same cloth with SBD: every mode stiff (left), and the weft soft (right), where the cloth stretches down to the ground while keeping its width](images/sbd.jpg)

## The strain of an element

Take a triangle or a tetrahedron. Its rest edges, written in a material frame, are the columns of Q (2×2 or 3×3), and its edges now are the columns of P. The deformation gradient and the strain tensor are

```
F = P Q⁻¹ = [f₁ … f_d],   S = Fᵀ F,   Sᵢⱼ = fᵢ · fⱼ
```

with d = 2 for a triangle and 3 for a tetrahedron. The diagonal entries Sᵢᵢ = |fᵢ|² measure stretch along each material axis, and the off-diagonal Sᵢⱼ measure shear between two axes. With cᵢ the columns of Q⁻¹, the gradients are

```
∂Sᵢⱼ/∂pₖ = fⱼ cᵢ[k] + fᵢ cⱼ[k]   (k = 1 … d),   ∂Sᵢⱼ/∂p₀ = -Σₖ ∂Sᵢⱼ/∂pₖ
```

S is the same under any rotation, so no polar decomposition is needed.

**The material frame.** A tetrahedron's frame is the world's. A triangle's has its first axis u along a warp direction, x by default, projected into the triangle's plane, and its second axis v across it in that plane. The paper builds the frame from texture coordinates; the app's cloth is a grid, so its warp is the grid's x and its weft the grid's z.

## The constraints

Each constraint C is projected as in PBD:

```
Δpₖ = -k C / (Σⱼ wⱼ |∇ⱼC|²) · wₖ ∇ₖC
```

with its own stiffness k:

| Constraint | C | |
|---|---|---|
| stretch along axis i | \|fᵢ\| − 1 | The paper's modification of Sᵢᵢ − 1: its gradient keeps its direction along the projection, so one projection meets it exactly. |
| shear between i and j | Sᵢⱼ / (\|fᵢ\|\|fⱼ\|) | Normalised, the cosine of the angle between the material axes, so that resisting shear does not also resist stretch. |
| area (triangle) | \|f₁ × f₂\| − 1 | The triangle's area over its rest area, minus 1. |
| volume (tetrahedron) | det F − 1 | The tetrahedron's volume over its rest volume, minus 1. |

The first forms, Sᵢᵢ − 1 and Sᵢⱼ, which the Game Engine Gems 3 code used, are switches in the solver and the app (`modified_stretch`, `normalized_shear`). A different stiffness per axis gives an anisotropic material. In the picture above, the weft's stiffness is 0.1 and the warp's 1: the cloth stretches down to the ground but keeps its width.

Bending is not a strain (it is extrinsic), so it is handled separately. OpenCloth uses PBD's triangle bending; the paper uses the dihedral angle. The prediction, the damping (global and towards the rigid motion), the mouse and the ground are `PbdSolver`'s. A step:

```cpp
sbd.Predict(p, h, wind);           // gravity, damping, predicted positions
sbd.Project(p, mouse, ground);     // per iteration: every element's stretch, shear, area; bending; mouse; ground
... contacts on sbd.predicted() ...
sbd.Finish(p, h);                  // v = (predicted - x) / h, x = predicted
```

The stiffnesses are PBD's, 0 to 1 per step: how much of the error a step removes, not a material's modulus. For a real stiffness, see [[XPBD]].

## Checks

`test_sbd` checks the following:

* Every constraint's gradient against central differences, for a deformed triangle and tetrahedron, in both forms.
* At rest, and after a rigid rotation and translation, nothing moves.
* A triangle stretched 60 % along its warp is back at its rest length after one projection of |f_u| − 1. One projection of S_uu − 1 does not get there.
* The normalised shear leaves a pure stretch alone, and removes a shear.
* A squashed triangle and tetrahedron get their area and volume back.
* A hanging cloth with a soft weft (stiffness 0.2) stretches 27 % across it and less than 0.1 % along the warp; with every mode stiff, 0.7 % and 0.1 %.
* The soft body settles.

`test_stability` (and its web version) runs SBD through the drop, the drag and the release: finite, bounded energy, settled.

## In the app

* **iterations** (10) and **substeps** (1; ten in the contact scenes).
* **A stiffness per mode**, from 0 to 1 per step:
  * cloth: stretch u (warp), stretch v (weft), shear uv, area and bending;
  * soft body: stretch x, y and z, shear xy, xz and yz, and volume.
* **The two forms** as switches.
* **PBD's damping, gravity and the mouse.** In the contact scenes no velocity damping (only the rigid-motion damping), as PBD; self-collision, CCD and predictive contacts in the **Collision** panel ([[Collision]]).

It takes the [[Wind]].

`demos/sbd` is the cloth with every mode stiff. U and V make the warp or the weft soft (0.1) or stiff, S the shear, and A keeps the area. The title shows which.

## References

1. M. Müller, N. Chentanez, T.-Y. Kim and M. Macklin, "Strain Based Dynamics", Symposium on Computer Animation 2014, pp. 149–157.
2. M. M. Movania, "Simulating Soft Bodies Using Strain Based Dynamics", in E. Lengyel (ed.), *Game Engine Gems 3*, A K Peters 2016, chapter 12, pp. 159–181.
3. M. Müller, B. Heidelberger, M. Hennix and J. Ratcliff, "Position Based Dynamics", J. of Visual Communication and Image Representation 18(2), 2007.

On the GPU, the triangles in 8 groups that share no particle: [[SBD on the GPU]].

_Last modified: 24 December 2026_
