A common question is how Jakobsen's Verlet-based approach differs from position based dynamics (PBD).

Every cloth simulation method does the same three things in each step:

1. compute the external forces (gravity, wind, damping)
2. apply the constraints, or compute the internal forces of the springs
3. integrate positions and velocities

The simulation solves the second order equation of motion `M·a + C·v + K·x = F_ext` by integrating two first order equations, one for position and one for velocity. With explicit Euler integration these are:

```
v(t+dt) = v(t) + dt·a(t)
x(t+dt) = x(t) + dt·v(t)
```

**Verlet** is an integration scheme. It replaces the two equations with a single equation for the new position, and the velocity is only implied by the last two positions:

```
x(t+dt) = 2·x(t) - x(t-dt) + a(t)·dt²
v(t)   ≈ (x(t) - x(t-dt)) / dt
```

**Position based dynamics** is an algorithm. It first predicts new positions with a simple explicit step. Because that prediction is not accurate enough, it then moves the predicted positions directly until they satisfy the constraints (distance, bending, collision and so on). Finally it derives the new velocities from the corrected positions. Details are in Müller et al., [Position Based Dynamics](http://www.matthiasmueller.info/publications/posBasedDyn.pdf), and in the SIGGRAPH 2008 course notes [Realtime Physics](http://www.matthiasmueller.info/realtimephysics/).

So Verlet is an integration scheme, while PBD is an algorithm that can use Verlet (or another scheme) in its final step to obtain the new positions.

In OpenCloth:

* **Verlet** is in the core as `IntegrateVerlet()` with `VerletVelocities()` (`opencloth/mass_spring.h`), followed by Provot's [[Strain Limiting]] on the positions only (`LimitStrainPositions()`); it is `demos/verlet` and the method "Verlet" of both [[OpenCloth App]]s, after the 0.1 demo `OpenCloth_Verlet`. Its GPU versions are on [[Verlet Integration on the GPU]] and [[Position-Based Cloth on the GPU]] (Jakobsen's Verlet with constraints, as Simon Green ran it in fragment shaders).
* **PBD** is in the core as `PbdSolver` (`opencloth/pbd.h`): distance constraints and, by default, Kelager's triangle bending constraint, including the case where the triangle has folded over; velocity and centre-of-mass damping, per 1/60 s whatever the substeps; the mouse as a constraint. `InitSprings()` puts it on the mass-spring methods' and XPBD's springs instead, a distance constraint on each with the stiffness one XPBD iteration would have, w / (w + 1/(ks h²)), so its cloth is as soft as XPBD's. It is `demos/pbd` and the method "PBD" of both apps, after the 0.1 demo `OpenCloth_PositionBasedDynamics`; the Collision panel gives it self-collision, CCD and predictive contacts ([[Collision]]; the 0.1-era "PBD + self-collision" was this, see [[PBD Self-Collision with CCD]]). In the [[Contact Benchmarks]] it takes ten substeps, XPBD's springs and no velocity damping: the 0.1 demo's 0.98 a frame slowed its cloth turning with the spinning sphere more than the friction gave back, and it slid off.
* Its successors in OpenCloth: [[XPBD]] (the stiffness no longer depends on the iterations), [[Strain Based Dynamics]] (constraints on the strain tensor) and, for an inextensible cloth, [[Efficient Simulation of Inextensible Cloth]] (the same distance constraints solved together by Newton's method instead of one at a time).

Further reading:

* T. Jakobsen, [Advanced Character Physics](http://www.gamasutra.com/resource_guide/20030121/jacobson_01.shtml), GDC 2001
* M. Müller et al., [Position Based Dynamics](http://www.matthiasmueller.info/publications/posBasedDyn.pdf)

_Last modified: 23 December 2026_
