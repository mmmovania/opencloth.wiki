Vertex block descent (VBD) solves implicit Euler's step as an energy minimum, one particle at a time. Since 0.45 it is in the core as `opencloth::VbdSolver` (`core/include/opencloth/vbd.h`, #32), in `demos/vbd`, and in both [[OpenCloth App]]s as "VBD". It runs on the mass-spring methods' springs, or on StVK triangles and tetrahedra, all from the shared energy layer (see [[Core Library]]).

![VBD: each particle's colour on the cloth (left), and a cloth of StVK triangles falling onto the torus (right)](images/vbd.jpg)

## Implicit Euler as a minimum

A step of implicit Euler from positions xₜ and velocities vₜ is the minimum of the incremental potential

```
G(x) = Σᵢ mᵢ / (2h²) |xᵢ − yᵢ|² + E(x),   y = xₜ + h vₜ + h² a_ext
```

y is where the particles would go with no elastic forces, and E is the elastic energy. At the minimum, ∇G = 0: mᵢ (xᵢ − yᵢ) / h² = −∂E/∂xᵢ, which is backward Euler's equation. Newton's method solves for every particle at once, with a sparse 3n × 3n system per iteration. The core's implicit Euler (Baraff and Witkin) takes one linearised step of it.

## One particle at a time

VBD (Chen, Liu, Yang and Yuksel 2024) goes through the particles one at a time, Gauss-Seidel style. Each particle moves to the minimum of G with the others held still, by one Newton step on its own 3 × 3 block:

```
fᵢ = −mᵢ/h² (xᵢ − yᵢ) − Σⱼ ∂Eⱼ/∂xᵢ
Hᵢ =  mᵢ/h² I         + Σⱼ ∂²Eⱼ/∂xᵢ²
xᵢ += Hᵢ⁻¹ fᵢ        (skipped when det Hᵢ is about 0)
```

The sums run over the energies Eⱼ the particle is part of: its springs, triangles or tetrahedra. Each update lowers G, or nearly, so a step that is cut short after a few iterations is still stable. The cloth then loses energy instead of gaining it.

**Colours.** The particles are coloured so that no energy has two particles of one colour. Those of a colour then do not depend on each other: their order does not matter, and on a GPU they all move at once (see [[VBD on the GPU]], where the grid needs only 5 colours). The core colours them greedily, each particle taking the lowest colour none of its neighbours has. The springs, which reach two particles along a row, need 7 colours on the grid; StVK triangles need 5, and the soft body's tetrahedra 5. Display > Vertex colours (VBD) in the app draws each particle's share of the surface in its colour, as in the picture.

## In OpenCloth

The energies come from `opencloth/energy.h`:

* **Springs** (`AddSprings()`): the springs of `MakeSprings()`, edges and bending springs, as the mass-spring methods and XPBD use them. Each block is the spring's clamped Hessian.
* **StVK triangles and tetrahedra** (`AddTriangles()`, `AddTets()`): St. Venant-Kirchhoff elements, with Lamé parameters from Young's modulus and Poisson's ratio. `StvkVertex()` gives one vertex's gradient and its own block without the rest of the Hessian. A cloth of triangles takes the bending springs for its bending.

**Positive semidefinite blocks.** A spring under compression, or a squeezed StVK element, has a block with negative eigenvalues. VBD keeps the spring's clamped block and projects each element's block onto the nearest positive semidefinite matrix (`ProjectPositiveSemidefinite()`, the negative eigenvalues set to 0). The paper keeps them as they are. The minimum is the same either way; the projection only keeps each step going downhill.

**Damping** is Rayleigh's, proportional to each energy's stiffness and acting on the relative motion of its particles this step: with β in seconds,

```
fᵢ −= β/h Σₖ ∂²Eⱼ/∂xᵢ∂xₖ (xₖ − xₜ,ₖ),   Hᵢ += β/h ∂²Eⱼ/∂xᵢ²
```

For a spring it acts along the spring only, β ks n nᵀ on the two ends' relative displacement, so β = −kd/ks is the spring's own damping kd, as XPBD's. For a StVK element, `StvkVertex()` gives the particle's row of the Hessian times every corner's displacement. The paper's damping uses only the particle's own displacement, ∂²Eⱼ/∂xᵢ² (xᵢ − xₜ,ᵢ). That also damps a rigid motion: with the springs' kd, the cloth falls as if through honey, reaching in one second the height a free cloth reaches in half.

**The initial guess.** A step starts from the previous position, from inertia (x + h v), from y, or adaptively (the default): x + h v + h² ã, where ã is a_ext scaled by how much of it the last step's acceleration had, from 0 to 1. A cloth resting on the ground then starts where it is, not below it.

**Chebyshev acceleration** (ρ > 0; off in the apps): after each iteration's sweep over the colours,

```
x⁽ⁿ⁾ = ωₙ (x̄⁽ⁿ⁾ − x⁽ⁿ⁻²⁾) + x⁽ⁿ⁻²⁾,   ω₁ = 1,   ω₂ = 2 / (2 − ρ²),   ωₙ = 4 / (4 − ρ² ωₙ₋₁)
```

On a stretched cloth, 30 iterations leave the gradient of G 3.7 times the weight of a particle with it, against 13.6 without. With only a few iterations a step, though, it overshoots and the cloth gains energy: a cloth swinging from two corners, with 10 substeps of 4 iterations and ρ 0.9, ends 28 J above the energy it started with, where without it, it loses 1 J. It is for many iterations a step, so the apps leave it off.

**Contacts** are penalty energies, as in the paper. The caller finds the obstacles' contacts (the ground, the ellipsoid, the table, the torus) at y, where the particles would go without the elastic forces, and hands them to the solver. A contact is a plane through the surface point with its normal n. While a particle is behind it by d = n · (target − x) > 0, it adds

```
E = k_c/2 d²,   λ = k_c d,
friction: f = −μ λ f₁(|u|) u / |u|,   H += μ λ f₁(|u|)/|u| (I − n nᵀ)
```

u is the particle's sliding this step, and f₁ rises smoothly from 0 to 1 over |u| < ε_v h, so slow sliding is held by static friction. A "stop" contact holds the particle along the surface with k_c instead. After the solve, whatever is still inside is pushed onto the surface, found where it is then. Self-collision, as for XPBD, is a checkbox in the app: `SelfCollision::Resolve` from where the particles were to where VBD put them.

A step:

```cpp
vbd.Predict(p, h, wind);           // y, and the initial guess in vbd.positions
vbd.contacts = ...;                // the obstacles' contacts at vbd.Inertia()
vbd.Solve(p, mouse, h);            // 'iterations' sweeps over the colours
... push out, self-collision, on vbd.positions ...
vbd.Finish(p, h);                  // v = (positions − x) / h, x = positions
```

## Checks

`test_vbd` checks VBD on springs, StVK triangles and StVK tetrahedra:

* No energy has two particles of one colour, and every particle has one colour. Going through each colour's particles the other way round gives the same 30 steps to the last bit.
* A step solved to convergence is the minimum of G: its gradient is about 10⁻¹¹ of a particle's weight. It is also the minimum that Newton's method finds on the whole system with the exact Hessian, to 10⁻¹⁴ m. G never goes up from one iteration to the next.
* Chebyshev acceleration gets nearer the minimum in the same iterations, and reaches the same one.
* On the same springs, a converged step is within 1.2 % of XPBD's converged step and 4.5 % of the linearised implicit Euler step. XPBD moves each particle along the constraints' gradients of the moment it is projected, so even converged it is not quite at the minimum.
* A hanging cloth settles where implicit Euler's does, with 10 iterations a step or 5 substeps of 2.
* A spring pulled and let go loses exactly implicit Euler's energy, a factor 1/(1 + (ωh)²) a step, and Rayleigh damping takes the rest.
* A particle sliding on the ground at 2 m/s with friction 0.5 stops after 0.42 m, where v²/(2μg) is 0.41 m. A cloth dropped on the ground comes to rest on it.
* A cloth or a soft body moving rigidly with no gravity keeps its shape and its momentum, with Rayleigh damping on: it damps only the relative motion.

`test_energy` checks `StvkVertex()` against the full Hessian and `ProjectPositiveSemidefinite()`. `test_stability` (and its web version) runs VBD on the springs and on StVK triangles through the drop, the drag and the release, with both contacts: finite, bounded energy, settled, and the cloth never inside the ellipsoid. The web app's `core.VbdSolver` is checked in `test_collision.mjs`.

## In the app

* **material**: the mass-spring springs (ks and kd as the other methods), or StVK: the cloth's triangles (1000 N/m, Poisson's ratio 0.3, β 0.0005 s, bending springs 600 N/m) or the soft body's tetrahedra (30 kPa, 0.33, β 0.002 s).
* **substeps** (10) and **iterations** per substep (2).
* **Chebyshev ρ** (0: off), the **initial guess** (adaptive), and whether the blocks are made **positive semidefinite**.
* **contact stiffness** (10⁴ N/m) and the friction's **ε_v** (0.01 m/s).
* **gravity** and the **mouse** (a zero-length spring limited to its max force); self-collision and CCD are the **Collision** panel's, shared by every CPU method ([[Collision]]). In the contact scenes the obstacles' contacts are its penalty energies, with friction relative to a spinning sphere's surface.
* The panel shows the number of colours and the largest stretch. Display > Vertex colours (VBD) shows the colours.

It takes the [[Wind]]. With the same substeps and iterations, a VBD step costs about three times an XPBD step: each particle gathers all its energies and solves a 3 × 3 system, where XPBD visits each constraint once.

`demos/vbd` is the cloth on the springs. M switches to StVK triangles, Up and Down change the iterations, and C turns the Chebyshev acceleration (ρ 0.9) on and off. The title shows them, the colours and the largest stretch.

## References

1. A. H. Chen, Z. Liu, Y. Yang and C. Yuksel, "Vertex Block Descent", ACM Transactions on Graphics 43(4), SIGGRAPH 2024, article 116.
2. D. Baraff and A. Witkin, "Large Steps in Cloth Simulation", SIGGRAPH 1998.
3. E. Sifakis and J. Barbič, "FEM Simulation of 3D Deformable Solids", SIGGRAPH 2012 course notes.
4. M. Macklin, M. Müller and N. Chentanez, "XPBD: Position-Based Simulation of Compliant Constrained Dynamics", Motion in Games 2016.

_Last modified: 24 December 2026_
