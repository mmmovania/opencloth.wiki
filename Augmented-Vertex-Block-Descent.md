Augmented vertex block descent (AVBD) is [[Vertex Block Descent]] with an augmented Lagrangian, so that constraints can be hard. Since 0.45 it is in the core as `opencloth::VbdSolver` with `augmented` on (`core/include/opencloth/vbd.h`, #62), in `demos/avbd`, and in both [[OpenCloth App]]s as "AVBD".

![AVBD: an inextensible cloth on the ellipsoid (left) and falling onto the torus (right)](images/avbd.jpg)

## What VBD cannot do

VBD moves each particle to the minimum of the incremental potential with its neighbours held still. A constraint there is only a stiff spring, and stiffness causes two problems:

* **No hard constraints.** An infinitely stiff spring has no energy to minimise. A very stiff one makes each particle's 3 × 3 system ill-conditioned.
* **High stiffness ratios.** With springs of 10⁷ N/m on particles of 7 g, the springs are 4000 times stiffer than the particles' inertia (m/h²). A few Gauss-Seidel iterations do not converge, and the cloth gains energy.

## The augmented Lagrangian

AVBD (Giles, Diaz and Yuksel 2025) gives each constraint C a penalty stiffness k and a Lagrange multiplier λ, and the energy

```
E_c = k/2 C² + λ C
```

VBD minimises it as any other energy: force −(k C + λ) ∇C, Hessian k ∇C ∇Cᵀ plus the geometric term (λ⁺ ∂²C/∂x², replaced by its columns' norms on the diagonal so that it stays positive definite). After every iteration, the dual step updates each constraint:

```
λ ← k C + λ          (clamped to its bounds, for an inequality)
k ← k + β |C|        (up to k_max, while λ is inside its bounds)
```

λ carries the force the constraint needs, whatever k is, so a hard constraint is met without an infinite k. k grows only where the error stays.

Each step warm starts from the last one: λ ← α γ λ and k ← max(γ k, k_start). A hard constraint's error at the start of the step is corrected by 1 − α of it, C ← C − α C_start, like Baumgarte stabilisation.

## In OpenCloth

| | Constraint | λ |
|---|---|---|
| **Hard springs** (`VbdSpring::hard`) | C = \|x_a − x_b\| − rest ≤ 0 | ≥ 0: tension only |
| **Finite springs** | ks/2 (\|x_a − x_b\| − rest)², with k ramping from k_start up to ks | none |
| **Contacts** (an obstacle's: ground, ellipsoid, table, torus) | C = n · (x − target) ≥ 0 | ≤ 0: pushing only |
| **Friction** | C = the sliding this step, in the tangent plane | in the cone \|λ_t\| ≤ μ \|λ_n\| |

A few choices differ from the paper, each for a measured reason:

* **Hard springs are inequalities.** An inextensible cloth cannot follow a doubly curved surface without folding. As equalities, the constraints fought the ellipsoid's contacts, λ grew without bound, and the cloth gained energy. Tension-only, the cloth is inextensible but buckles freely.
* **k_start is a multiple of the particles' m/h².** The paper leaves k_start open. A value in N/m would not suit both a 7 g particle of cloth and a 1 kg one, so each constraint starts as stiff as its particles' inertia.
* **β is the paper's 10.** A faster ramp (10⁶) made k thousands of times m/h² within a step. A cloth pulled hard against its pins by the mouse (500 N) then gained energy.
* **Contacts warm start λ with γ alone.** A contact has no error from before the step to leave. With α, a resting particle would lose half its support every step and sink until k C made it up.
* **While sliding, friction's Hessian uses the secant stiffness** |λ_t| / |u| (the paper's eq. 14). With the full k_t, the step held the particle back as if it were sticking, and a sliding particle went 40 % too far.

Defaults: α 0.9, β 10, γ 0.99, k_start 1 (× m/h²), k_max 10⁹. With α 0.5 or 0.8 the cloth corrected its stretch faster, but when the mouse let go of a cloth it had pulled with 500 N, correcting the stretch it left gave the cloth up to 18 J it never had. Chebyshev acceleration is not used with AVBD. What the app's contacts leave inside after the solve is pushed out, as for VBD.

## Checks

`test_avbd` checks:

* With nothing hard and every spring below k_start, AVBD's steps are VBD's to the last bit.
* A pendulum on a hard rod keeps its length within 0.01 % for 10 s and never gains energy. A chain of ten hard links stays within 2 % with four iterations.
* With springs of 10⁷ N/m and 2 iterations a step, VBD's cloth gains over 100 J and AVBD's none.
* An inextensible hanging cloth (20 substeps of 2 iterations) stretches less than 1 %.
* A 1 kg particle rests on the ground pushed by exactly its weight, 9.81 N, with no penetration. A penalty of 10⁴ N/m lets it sink 8 mm.
* On a 20° slope, friction 0.5 holds a particle still. Friction 0.2 lets it slide g (sin − μ cos) t²/2, to 0.1 %. A particle sliding on the ground at 2 m/s with friction 0.5 stops after v²/(2μg), to 0.5 %.

`test_stability` (and its web version) runs AVBD with an inextensible cloth through the drop, the drag and the release, with both contacts: finite, bounded energy, settled. The web app's checks are in `test_collision.mjs`.

## In the app

* **material**: the springs (with **inextensible**: the structural and shear springs hard), or StVK triangles and tetrahedra (as VBD's, with the contacts hard).
* **substeps** (20) and **iterations** (2): a hard cloth needs its constraints met within the step, and small steps do that best. With 10 substeps of 2 iterations the inextensible cloth stretches about 1.5 %, with 20 about 0.6 %.
* **α**, **β**, **γ** and **k start**.
* Gravity, the mouse and the vertex colours, as VBD's; self-collision and CCD in the **Collision** panel ([[Collision]]).

`demos/avbd` is the inextensible cloth. I switches the springs back to 500 N/m, and Up and Down change the iterations. The title shows the largest stretch.

On the GPU, its state in textures and a pass for the dual step: [[AVBD on the GPU]].

## References

1. C. Giles, E. Diaz and C. Yuksel, "Augmented Vertex Block Descent", ACM Transactions on Graphics 44(4), SIGGRAPH 2025, article 90.
2. A. H. Chen, Z. Liu, Y. Yang and C. Yuksel, "Vertex Block Descent", ACM Transactions on Graphics 43(4), SIGGRAPH 2024, article 116.
3. J. Nocedal and S. J. Wright, *Numerical Optimization*, 2nd edition, Springer 2006, chapter 17: the augmented Lagrangian method.

_Last modified: 24 December 2026_
