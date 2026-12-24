Projective dynamics (PD) solves implicit Euler's step with one matrix that never changes. Since 0.45 it is in the core as `opencloth::PdSolver` (`core/include/opencloth/pd.h`, #33), in `demos/pd`, and in both [[OpenCloth App]]s as "PD". It runs on the mass-spring methods' springs (Liu et al.'s fast mass-spring) or on strain constraints on triangles and tetrahedra (Bouaziz et al.).

![PD: the cloth on the mass-spring springs (left), and on strain constraints, falling onto the torus (right)](images/pd.jpg)

## Implicit Euler as a minimum, again

As for [[Vertex Block Descent]], a step of implicit Euler is the minimum of

$G(x) = \sum_i m_i / (2h^2) |xᵢ − yᵢ|² + E(x), $   

$y = xₜ + h vₜ + h^2 a_ext$


PD asks every energy to be a weighted squared distance to a set (a constraint):

$E_c = w_c/2 |A_c x − p_c|²,$   
$p_c =$ the point of the set nearest to $A_c x$


| Constraint | A x | The set | Weight | The energy at the projection |
|---|---|---|---|---|
| spring | x_a − x_b | vectors of the rest length | ks | ks/2 (\|x_a − x_b\| − rest)², the mass-spring spring |
| triangle | F (3 × 2) | rotations: R from the polar decomposition | 2 μ A | μ A \|F − R\|², corotated elasticity's shear part |
| tetrahedron | F (3 × 3) | rotations | 2 μ V | μ V \|F − R\|² |

F is the element's deformation gradient, linear in its corners' positions, so every A is a constant matrix. The strain constraint is as-rigid-as-possible: it has no volume term (corotated elasticity's λ). Bending is the bending springs.

## Local and global steps

PD minimises over x and the projections p in turn:

```
local    every p_c = the projection of A_c x           (each on its own: cheap, parallel)
global   (M/h² + Σ w_c A_cᵀ A_c) x = M/h² y + Σ w_c A_cᵀ p_c
```

Neither step can raise G, so the iterations go downhill to implicit Euler's step. The global matrix depends only on the masses, h and the constraints, never on x. It is factored once, as L Lᵀ, and every iteration after that is three solves, one each for x, y and z. The grid numbers its particles row by row, so the matrix is banded (bandwidth 42 for the 20 × 20 cloth with its bending springs), and the core's banded Cholesky factorization, the one IMEX uses, does it. The matrix is factored again only when h, the masses or the pinned particles change.

**Solving for x − y.** The solver solves (M/h² + L)(x − y) = Σ w Aᵀ (p − A y) instead. That is the same system, but its right-hand side is small, so the float build loses no accuracy to two large, nearly equal terms. It also takes care of pinned particles: they are left out of the matrix, stay where the caller puts them (their x − y is 0), and the springs and elements to them see them there.

**Chebyshev acceleration** (Wang 2015) is an option: from the fourth iteration on, x⁽ⁿ⁾ = ωₙ (x̄⁽ⁿ⁾ − x⁽ⁿ⁻²⁾) + x⁽ⁿ⁻²⁾. On a stretched cloth, 30 iterations leave the gradient of G at 0.29 of a particle's weight without it, and 0.001 with ρ 0.9.

**What PD leaves to the caller.** The mouse is a force on y (the mouse spring, limited to its max force). Contacts are handled as XPBD handles them, on the solved positions with Coulomb friction. There is no damping besides implicit Euler's own: a damping term would either change the matrix with the velocities or damp rigid motion (see [[Vertex Block Descent]]).

A step:

```cpp
pd.Predict(p, h, wind, mouse);     // y, the first guess y; the matrix factored if needed
pd.Solve(p, h);                    // 'iterations' local and global steps
... contacts on pd.positions ...
pd.Finish(p, h);                   // v = (positions − x) / h, x = positions
```

## PD and VBD

Both solve the same minimisation, with different strategies:

* **PD** takes one global step per iteration, the whole cloth at once, with a fixed matrix. Its local steps are trivially parallel and its global solves cost the same every time.
* **VBD** takes one Newton step per particle with the exact (local) Hessian. It needs no factorization, and new constraints or contacts cost nothing to add.

On the same springs, the two converge to the same step: `test_pd` checks it to 10⁻¹⁴ m. With the apps' 10 substeps of 2 iterations, PD costs about 1.5 ms a frame on the 20 × 20 cloth, against about 1 ms for XPBD and 3 ms for VBD.

## Checks

`test_pd` checks PD on springs, triangle strain and tetrahedron strain:

* A step solved to convergence is the minimum of G: its gradient is about 10⁻¹¹ of a particle's weight. G never goes up from one iteration to the next.
* On the springs, a converged step is VBD's converged step, to 10⁻¹⁴ m.
* Chebyshev acceleration gets nearer the minimum in the same iterations.
* The matrix is factored once over 30 steps, and again only when a particle is pinned or unpinned or h changes. A pinned corner moved 0.5 m by the caller pulls the cloth along, its spring stretched under 10 %.
* A hanging cloth settles within 0.01 mm of implicit Euler's shape on the same springs.
* A spring loses exactly implicit Euler's energy, a factor 1/(1 + (ωh)²) a step.
* A cloth or a soft body moving with no gravity keeps its shape and its momentum. The mouse pulls a corner.

`test_stability` (and its web version) runs PD on the springs and on strain constraints through the drop, the drag and the release, with both contacts: finite, bounded energy, settled. The web app's `core.PdSolver` is checked in `test_collision.mjs`, against VBD too.

## In the app

* **material**: the mass-spring springs (ks), or strain constraints: the cloth's triangles (Young's modulus × thickness 1000 N/m, Poisson's ratio 0.3, μ from them) with the bending springs, or the soft body's tetrahedra (30 kPa, 0.33).
* **substeps** (10) and **iterations** per substep (2), as XPBD and VBD.
* **Chebyshev ρ** (0: off; with 2 iterations a step it never starts).
* **gravity** and the **mouse**; self-collision and CCD in the **Collision** panel ([[Collision]]).
* The panel shows the matrix's size and bandwidth, how often it was factored, and the largest stretch.

It takes the [[Wind]]. `demos/pd` is the cloth on the springs. M switches to strain constraints, Up and Down change the iterations, and C turns the Chebyshev acceleration on and off.

## References

1. T. Liu, A. W. Bargteil, J. F. O'Brien and L. Kavan, "Fast Simulation of Mass-Spring Systems", ACM Transactions on Graphics 32(6), SIGGRAPH Asia 2013, article 214.
2. S. Bouaziz, S. Martin, T. Liu, L. Kavan and M. Pauly, "Projective Dynamics: Fusing Constraint Projections for Fast Simulation", ACM Transactions on Graphics 33(4), SIGGRAPH 2014, article 154.
3. H. Wang, "A Chebyshev Semi-Iterative Approach for Accelerating Projective and Position-based Dynamics", ACM Transactions on Graphics 34(6), SIGGRAPH Asia 2015.
4. A. H. Chen, Z. Liu, Y. Yang and C. Yuksel, "Vertex Block Descent", ACM Transactions on Graphics 43(4), SIGGRAPH 2024, article 116.

On the GPU, each iteration one pass with one Jacobi sweep of the global step and Chebyshev acceleration: [[Projective Dynamics on the GPU]].

_Last modified: 24 December 2026_
