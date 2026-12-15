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

* `OpenCloth_Verlet` and the GPU Verlet demos use Verlet integration of a mass-spring model, with [[Strain Limiting]] correcting X only.
* `OpenCloth_PositionBasedDynamics` uses distance constraints and, by default, Kelager's triangle bending constraint (`USE_TRIANGLE_BENDING_CONSTRAINT`), including the case where the triangle has folded over.

Further reading:

* T. Jakobsen, [Advanced Character Physics](http://www.gamasutra.com/resource_guide/20030121/jacobson_01.shtml), GDC 2001
* M. Müller et al., [Position Based Dynamics](http://www.matthiasmueller.info/publications/posBasedDyn.pdf)

_Last modified: 11 December 2026_
