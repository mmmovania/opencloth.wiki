XPBD, extended position based dynamics, keeps PBD's way of working (move the particles until the constraints hold, then take the velocities from how far they moved) but gives every constraint a real stiffness. Since 0.45 it is in the core as `opencloth::XpbdSolver` (`core/include/opencloth/xpbd.h`, #31), in `demos/xpbd`, and in both [[OpenCloth App]]s as "XPBD". It is the first of the newer solvers on the shared energy layer (see [[Core Library]]).

![XPBD: the cloth on the springs of the mass-spring methods (demos/xpbd), and the soft body on its tetrahedra's edges](images/xpbd.jpg)

## Why PBD's stiffness is not a stiffness

PBD (see [[Verlet and PBD]]) moves the particles of each constraint C(x) = 0 by a fraction k of the way to satisfying it, every iteration. How stiff the cloth ends up depends on k, on the number of iterations and on the time step, not on a material. On the app's hanging cloth, the most-stretched spring after ten seconds stretches 39 % with 5 PBD iterations, 11 % with 20 and 2 % with 100: the cloth keeps getting stiffer as it is given more work.

## Compliance and a Lagrange multiplier

XPBD (Macklin, Müller and Chentanez 2016) gives each constraint a compliance α, the inverse of a stiffness k (for a spring, α = 1/k in m/N), and a Lagrange multiplier λ that adds up over the iterations of a step. For a constraint on particles i with inverse masses wᵢ, each iteration does

```
α̃ = α / h²,   γ = β / h
Δλ = (-C - α̃ λ - γ ∇C · (x - xₙ)) / ((1 + γ) Σᵢ wᵢ |∇ᵢC|² + α̃)
xᵢ += wᵢ ∇ᵢC Δλ,   λ += Δλ
```

xₙ are the positions at the start of the step, and β is the damping (for a spring, β = kd/ks, in seconds). The constraint's force is λ∇C/h², so −λ/h² is a spring's tension. With enough iterations, a step solves the equations of implicit Euler on the energies k/2 C². The stiffness then no longer depends on the iterations: with too few, the cloth is softer because the step has not converged, never stiffer.

On the same hanging cloth, XPBD's most-stretched spring stretches 41 % with 5 iterations, 15 % with 20, 6.5 % with 100 and 6.33 % with 500 or 2000. That is the springs' own answer: implicit Euler on the same springs gives 6.45 %.

**Small steps** (Macklin et al. 2019): many substeps of one iteration converge faster than one step of many iterations, and lose less energy. The app's default is 10 substeps of 2 iterations.

## In OpenCloth

The constraints come from the shared energy layer (`opencloth/energy.h`):

* **Springs.** `Init()` turns every spring of `MakeSprings()` into a distance constraint C = |xₐ − x_b| − rest (`EvalDistance`), with compliance 1/ks and damping −kd/ks; a spring of ks 0 (the bending springs when the triangle bending takes their place) is none. These are the same springs as the mass-spring methods use, edges and bending springs, so XPBD and they can be compared on the same material.
* **Triangle bending** (optional, `AddTriangleBending()`): PBD's bending constraint (Kelager et al. 2010, `EvalBendingConstraint`) with a stiffness of its own, instead of the bending springs.
* **The mouse**: a zero-length spring of the mouse's stiffness whose force is limited to its maximum, |λ|/h² ≤ max_force.
* **The ground, the ellipsoid and the still shapes** on the predicted positions after the iterations, with Coulomb position friction, then self-collision and CCD if they are on: the collision pass every CPU method has ([[Collision]]). (Until 0.5 the ground was one of the iterations' constraints, which put a particle back on it without friction.)

A step:

```cpp
xpbd.Predict(p, h, wind);           // v += h (g + f/m), predicted = x + h v, multipliers to 0
xpbd.Project(p, mouse, ground, h);  // the constraints, 'iterations' times
... contacts on xpbd.predicted ...
xpbd.Finish(p, h);                  // v = (predicted - x) / h, x = predicted
```

## Checks

`test_xpbd` checks the following:

* A mass on a spring settles at the stretch m g / k, with 1 iteration or 50, and the multiplier gives the spring's tension.
* A hanging cloth settles within 1 cm of implicit Euler's shape on the same springs, whether with 20 iterations a step (4 mm), 100 (0.1 mm) or 20 small steps of one (1 mm).
* One step from a stretched cloth, solved to convergence, lands within 10 % (about 5 %) of implicit Euler's step. Implicit Euler linearises the springs once. XPBD solves them as they are, but moves each particle along the constraint gradients of the moment.
* A cloth moving rigidly keeps its shape and its velocity.
* Damping takes the energy out of an oscillating spring; without it, small steps keep it swinging.
* The mouse's force stays below its limit.
* Triangle bending holds a clamped cloth up.

`test_stability` (and its web version) runs XPBD and XPBD with self-collision through the drop, the drag and the release. Both have bounded energy and settle, and with self-collision the cloth never passes through itself.

## In the app

* **substeps** and **iterations** per substep: 10 and 2 by default.
* **The springs**: ks and kd as for the mass-spring methods (500/500/600 N/m, kd −0.25).
* **bending**: the bending springs, or PBD's triangle bending with its own k and β.
* **The mouse**: ks and max force.
* **The largest stretch** of the springs now.
* The **Collision** panel's self-collision, CCD and predictive contacts, shared by every CPU method ([[Collision]]).

It runs on the cloth and on the soft body (the springs on the tetrahedra's edges), and takes the [[Wind]].

`demos/xpbd` is the cloth on the springs. Up and Down change the iterations, Left and Right the substeps, and the window title shows the largest stretch.

## References

1. M. Macklin, M. Müller and N. Chentanez, "XPBD: Position-Based Simulation of Compliant Constrained Dynamics", Motion in Games 2016.
2. M. Macklin, K. Storey, M. Lu, P. Terdiman, N. Chentanez, S. Jeschke and M. Müller, "Small Steps in Physics Simulation", Symposium on Computer Animation 2019.
3. M. Müller, B. Heidelberger, M. Hennix and J. Ratcliff, "Position Based Dynamics", J. of Visual Communication and Image Representation 18(2), 2007.
4. M. Kelager, S. Niebe and K. Erleben, "A Triangle Bending Constraint Model for Position-Based Dynamics", VRIPHYS 2010.

On the GPU, the springs in 12 groups that share no particle: [[XPBD on the GPU]].

_Last modified: 24 December 2026_
