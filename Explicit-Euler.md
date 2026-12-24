Explicit (forward) Euler is the simplest integrator: every quantity moves on with the rate it has at the start of the step. It is the method of the first OpenCloth demo, `OpenCloth_ExplicitEuler`, and since 0.2 it is in the core (`core/include/opencloth/mass_spring.h`), in `demos/explicit_euler` and in both [[OpenCloth App]]s as "Explicit Euler", with the midpoint (RK2) and Runge-Kutta (RK4) methods as options.

## The step

The cloth is the mass-spring cloth: a spring on every structural and shear edge and between the ends of every bending triple, with stiffness ks and damping kd along the spring, plus gravity, air drag and the mouse spring (`MakeSprings()`, `ComputeForces()`). With f the force on a particle at the start of the step:

$$
\begin{aligned}
x_{n+1} &= x_n + h v_n \\
v_{n+1} &= v_n + h \frac{f(x_n, v_n)}{m}
\end{aligned}
$$

Both updates use the old state, so the position moves with the old velocity. `IntegrateExplicitEuler()` does exactly this, in the 0.1 demo's order of operations, so the core gives the demo's positions to the last bit in float (`test_solvers`).

**Midpoint and RK4** evaluate the forces more than once a step: at the middle of the step for the midpoint method (`IntegrateMidpoint()`, two force evaluations), and at four points for classic Runge-Kutta (`IntegrateRK4()`). They cost two and four times as much, are second and fourth order accurate, and have larger regions of stability. The forces are recomputed through a callback, so any force model works with them.

## Why it needs small steps

Explicit Euler multiplies a mode $e^{\lambda t}$ by $R = 1 + h\lambda$ each step. It is stable only while $|1 + h\lambda| ≤ 1$, the disk of radius 1 round −1 in the plane of $h\lambda$. An undamped spring has $\lambda = \pm\iota\omega$, on the imaginary axis, outside that disk for any h: without damping explicit Euler always adds energy. The springs' damping $k_d$ pulls the modes into the disk, but $k_d$ is per spring while the particles get lighter on a finer grid, so the damping rate per kilogram grows as quads², and a fine cloth's overdamped mode $\lambda ≈ −d$ needs $h·d ≤ 2$. With the default 48 substeps, explicit Euler blows up from 37 quads per side.

The app's **auto substeps** (on by default) finds the springs' largest damping and stiffness rates by power iteration (`MaxSpringRates()`), turns them into the largest stable step (`ExplicitStableStep()`), and raises the substeps to it with a 5 % margin. The Stability tab of "plots" draws the region and the cloth's stiffest mode; see *Stable steps* on the [[OpenCloth App]] page, and [[Semi-Implicit Euler]], which reorders the two updates and is stable on undamped springs.

## Strain limiting

Even when stable, springs soft enough for a cheap step stretch visibly. The demos follow every step with Provot's strain limiting (`LimitStrain()`): a spring longer than 1.1 times its rest length has its ends moved back together, and their velocities changed to match. See [[Strain Limiting]].

## In the app and the demo

* **integrator**: explicit Euler, midpoint (RK2) or Runge-Kutta (RK4).
* **substeps** (48, more if the cloth needs them) and **auto substeps**.
* the springs (ks 500/500/600 N/m, kd −1), **air drag** (−1.25 /s), **gravity**, the mouse spring, **strain limiting** and its maximum stretch.
* "plots: stability" opens the region of stability.

`demos/explicit_euler` is the 0.1 demo on the core, 48 substeps, the ground and the ellipsoid, strain limiting. `demos/wind` is the same cloth in the [[Wind]]. `test_stability` runs explicit Euler, midpoint and RK4 through the drop, the drag and the release.

## References

1. A. Witkin and D. Baraff, "Physically Based Modeling", SIGGRAPH course notes, 1997–2001 (the differential equation basics, the circle test).
2. X. Provot, "Deformation Constraints in a Mass-Spring Model to Describe Rigid Cloth Behavior", Graphics Interface 1995.
3. E. Hairer, S. P. Nørsett and G. Wanner, *Solving Ordinary Differential Equations I*, Springer (regions of stability of Runge-Kutta methods).

_Last modified: 23 December 2026_
