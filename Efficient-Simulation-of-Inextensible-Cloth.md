Most woven fabrics do not stretch noticeably under their own weight, but a mass-spring cloth needs very stiff springs to stretch little, and stiff springs need small steps or many iterations. Goldenthal, Harmon, Fattal, Bercovier and Grinspun, **"Efficient Simulation of Inextensible Cloth"** (ESIC, SIGGRAPH 2007), make the warp and weft constraints instead, and enforce them with *fast projection*: a few Newton steps, each one sparse linear solve. Since 0.45 it is in the core as `opencloth::FastProjectionSolver` (`core/include/opencloth/fast_projection.h`), in `demos/esic`, and in both [[OpenCloth App]]s as "ESIC".

![ESIC: the cloth held within 0.1 % strain (left), and its warp and weft coloured by the forces that hold them (right)](images/esic.jpg)

## Constraints on the warp and the weft

A woven fabric is two sets of yarns at right angles, the warp and the weft. The yarns hardly stretch, but the weave lets them turn against each other, so the fabric shears easily. On a grid cloth, the yarns are the structural edges, between neighbours along a row or a column. ESIC makes each of them a constraint (eq. 1 and 2 of the paper):

$C(x_a, x_b) = |x_b − x_a|² / l − l = 0,$     
$∂C/∂x_b = 2 (x_b − x_a) / l = −∂C/∂x_a$

The shear (both diagonals of each quad) and the bending stay ordinary soft springs.

Why only the structural edges? Counting degrees of freedom: n particles have 3n. A triangle mesh has about 3n edges, so constraining all of them leaves almost nothing free: the mesh locks and cannot bend. A quad mesh has about 2n edges, which leaves about n free directions, the normal at each particle in a flat cloth. The cloth can bend and fold, but not stretch along its yarns.

## A step as velocity filters

A step is a chain of *velocity filters*, each of which corrects the previous one's result (paper section 4.4). This keeps the solver modular: the constraint filter does not need to know how the forces or the contacts are computed.

1. **The forces.** Gravity, the shear and bending springs, air drag, the wind and the mouse move the cloth to the candidate velocities ṽ and the unconstrained positions x₀ = x + h ṽ.
2. **Fast projection.** The positions are moved back onto the constraints, as described in the next section.
3. **Contacts, last** (paper section 6). The ground, the ellipsoid, the still shape and self-collision act on the projected positions. Then v = (x − x_start) / h.

The contacts can undo a little of the projection, but the next step's projection starts from wherever the cloth is: nothing is linearised once and carried forward, so errors do not accumulate.

## Fast projection

The constraint forces act along the constraint gradients. The question is where to evaluate those gradients.

* **SHAKE** (the classic method of molecular dynamics) takes them at the start of the step. For a quickly turning or stretching edge, no multiple of that direction reaches the constraint again: the Newton matrix becomes singular (the paper's cases Q1 to Q4, after Barth et al. 1994).
* **ESIC** takes them at the end of the step (*implicit constraint direction*). The paper shows that this step is the same as the closest point on the constraint manifold to x₀, distance weighted by mass ("step and project", their Theorem 1).
* **Fast projection** does not insist on the closest point, only a close one. From x₀ it takes a sequence of shortest steps, each onto the constraints linearised at the current point x_j (eq. 5 and 7):

$(∇C W ∇Cᵀ) y = C(x_j), $
          
$W = M^{-1}, ∇C at x_j, $  

$y = h^2 δλ $

$x_{j+1} = x_j − W ∇Cᵀ y $

It repeats while some edge's strain $|len − l| / l$ is over the *permissible strain* (Algorithm 1). Each step is Newton's method on C = 0, so it converges quadratically. In `test_fast_projection`, the largest strain falls 0.11, 0.01, 4·10⁻⁴, 3·10⁻⁷, 5·10⁻¹⁴ from one step to the next. With the app's 10 substeps, the cloth needs about 1.2 steps per substep to stay within 0.1 %.

The matrix has one row per edge. Two edges that share a particle k give an off-diagonal entry, w_k ± g_e · g_f. The core numbers the edges by their lower particle, so on a grid the matrix is banded (bandwidth 41 for the 20 × 20 cloth's 840 edges). The core's banded Cholesky factorization, the one IMEX and [[Projective Dynamics]] use, factors it at every projection step. The paper used PARDISO, a sparse direct solver; the banded factorization is the same idea for the grid.

Fast projection only approximates the closest point, but the paper shows its error is O(h²), the same order as a single Newton step of implicit Euler (their Figure 3). For one constraint it is exact: every correction is along the rod, so a pendulum's bob lands on the line from the pivot through $x₀$, the closest point of its circle.

## In OpenCloth

**The soft springs, implicit or explicit.** The paper does both: an implicit treatment of shear and bending for the ballet dancer, explicit for the runway (its Figures 7 and 8). Explicit springs are stable only for steps below about 2 √(m/k), with h |kd| / m below 2. The app's springs (500 and 600 N/m, kd −1) on the 20 × 20 cloth's 8 g particles need h under 0.85 ms, or 20 substeps. So the default is implicit Euler (Baraff and Witkin 1998, the core's `ImplicitEuler`, one linear solve), which is stable at the 10 substeps of XPBD, VBD and PD. Explicit is a setting, and the app says from how many substeps it is stable.

**Halving.** A step whose projection does not converge within 10 projection steps is taken again as two half steps, the paper's remedy for its case Q3 (dependent constraint directions), up to 3 times. This is cheap because the forces and the projection leave the particles as they were.

**A line search (not in the paper).** In the app's scene, the cloth is held by the two corners of one edge, exactly a cloth's width apart. That row can only be straight: it is the paper's case Q3, where the constraint directions become dependent. Near it, the full Newton step can overshoot, and the iterations bounce around the tolerance instead of converging. After a hard pull with the mouse, an unconverged step left velocities that added 161 J to the web app's cloth in `test_stability`.

The fast projection step solves the linearised constraints, so |C|² always falls along it at first. The solver halves the step until |C|² falls, and stops if it cannot. With this line search, the energy the C++ cloth gains after the drag fell from 1.1 % to 0.07 % of the initial energy, and the web cloth's from 161 J to 0.1 %.

**The permissible strain** is Algorithm 1's threshold, not a target length. An edge strained more than the tolerance is projected almost all the way back, since one Newton step takes 10 % to about 1%. So a cloth at 10 % does not hang 10 % lower: its edges creep up to 10 % and snap back. Compression counts too, as $|len − l| / l$.

**The constraint forces.** The multipliers summed over a projection, $λ = Σy / h^2$, give the force that held each edge, $|∇Cᵀ λ|$. `ConstraintForce()` returns it, and the app can colour the warp and the weft by it (Display > Constraint forces). The edges from the pinned corners and down the sides carry the weight, and the inside of a fold goes slack. A chain hanging at rest holds exactly the weight below each link, to $g h^2 / l$.

**The cloth only.** A tetrahedral mesh constrained on every edge would be rigid, so ESIC simulates the cloth whatever the scene's body.

**Cost.** About 5.5 ms a frame on the 20 × 20 cloth, with 10 substeps of about 1.2 factorizations each. That is more than XPBD (about 1 ms), PD (1.5 ms, which factors once) and VBD (3 ms), about as much as AVBD, which also makes the cloth inextensible. But ESIC holds every edge within 0.1 % at every step, where AVBD's inextensible cloth stretches up to 0.6 %. In the browser it is about 23 ms a step.

## Checks

`test_fast_projection` (run in double and in float):

* **Pendulum.** The projection lands on the closest point of the circle. The rod keeps its length to 10⁻¹⁰ m, and the pendulum never gains energy (it loses some to the projection, as PBD does).
* **Convergence.** The strain falls quadratically from one projection step to the next.
* **Hanging chain.** Each link holds the weight of the particles below it, to g h² / l.
* **Hanging cloth.** Every warp and weft edge stays within the permissible strain at every step, for 10 %, 1 %, 0.1 % and 0.01 %, at about one projection step a step. A tighter tolerance costs little more. A cloth at 10 % sags more than one at 0.1 %.
* **Free cloth.** A cloth flying with no gravity keeps its momentum to rounding (explicit springs, which act between pairs of particles).
* **Taut row.** A row pinned taut and pushed sideways (near case Q3) stays finite and goes back to its line, in half steps where a step does not converge.
* **Contacts.** The contacts run once per (half) step, after the projection. A dropped cloth comes to rest on the ground.

`test_stability` (and its web version) runs ESIC through the drop, the drag and the release with both contacts: finite, bounded energy, settled. `test_collision.mjs` checks the web app's `core.FastProjectionSolver` the same way, and the app's method over the ellipsoid.

## In the app

* **substeps** (10) and the **permissible strain** (0.001, that is 0.1 %).
* **projection steps** (at most 10 a step) and **halvings** (at most 3).
* **shear and bending**: implicit Euler or explicit, with their **ks** and **kd** (500 and 600 N/m, −1).
* **air drag**, **gravity** and the **mouse**; self-collision and CCD in the **Collision** panel ([[Collision]]), run after each of its (possibly halved) steps.
* The panel shows the largest strain, the projection steps per step, the halvings, and the matrix's size and bandwidth.
* Display > **Constraint forces** colours the warp and the weft by force.

It takes the [[Wind]]. `demos/esic` runs the cloth over the ellipsoid:

* T cycles the permissible strain (10 %, 1 %, 0.1 %, 0.01 %).
* E switches the springs between implicit and explicit Euler (explicit with the substeps it needs).
* The title shows the strain, the projection steps and the halvings.

## References

1. R. Goldenthal, D. Harmon, R. Fattal, M. Bercovier and E. Grinspun, "Efficient Simulation of Inextensible Cloth", ACM Transactions on Graphics 26(3), SIGGRAPH 2007, article 49. [Project page](https://www.cs.columbia.edu/cg/ESIC/esic.html).
2. E. Barth, K. Kuczera, B. Leimkuhler and R. Skeel, "Algorithms for Constrained Molecular Dynamics", Journal of Computational Chemistry 16(10), 1995 (SHAKE's failure cases).
3. E. Hairer, C. Lubich and G. Wanner, *Geometric Numerical Integration*, Springer, 2002 (manifold projection methods).
4. D. Baraff and A. Witkin, "Large Steps in Cloth Simulation", SIGGRAPH 1998 (implicit Euler for the soft springs).
5. X. Provot, "Deformation Constraints in a Mass-Spring Model to Describe Rigid Cloth Behavior", Graphics Interface 1995 (iterative strain limiting, which fast projection replaces; see [[Strain Limiting]]).
6. R. Bridson, R. Fedkiw and J. Anderson, "Robust Treatment of Collisions, Contact and Friction for Cloth Animation", SIGGRAPH 2002 (the velocity-filter view).

_Last modified: 23 December 2026_
