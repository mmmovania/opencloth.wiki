Semi-implicit Euler (also called symplectic Euler) is explicit Euler with one change: it updates the velocity first and moves the particles with the new velocity.

$$
\begin{alignedat}{2}
&\textbf{Explicit Euler} &\qquad\qquad &\textbf{Semi-implicit Euler} \\
&x(t+h) = x(t) + h \cdot v(t) & &v(t+h) = v(t) + h \cdot a(t) \\
&v(t+h) = v(t) + h \cdot a(t) & &x(t+h) = x(t) + h \cdot v(t+h)
\end{alignedat}
$$

The cost is the same, but the behaviour is very different. Explicit Euler adds a little energy every step and needs damping to stay stable. Semi-implicit Euler keeps an undamped oscillation on a closed curve, so it needs no damping and takes far larger steps.

It is the 0.1 demo `OpenCloth_SemiImplicit`. Since 0.4 it is in the core (`opencloth::IntegrateSemiImplicitEuler` in `mass_spring.h`), in `demos/semi_implicit_euler`, and in both [[OpenCloth App]]s as "Semi-implicit Euler", with the defaults of the demo: 24 substeps per 1/60 s, spring damping kd -0.25, air drag -1.25 /s and Provot's [[Strain Limiting]].

## The same steps as Verlet

Semi-implicit Euler moves a particle by h·v(t+h), so the new velocity is exactly the step just taken divided by h:

$$
v(t+h) = \frac{x(t+h) - x(t)}{h}
$$

Put that into the velocity update and the velocity drops out:

$$
x(t+h) = x(t) + \big(x(t) - x(t-h)\big) + h^2 \cdot a(t)
$$

That is position Verlet (see [[Verlet and PBD]]). The damping forces see the same velocity in both, $\frac{(x(t) - x(t-h))}{h}$, and Verlet's positions-only strain limiting changes $x(t) - x(t-h)$ by the same amount as the velocity correction of Provot's limiting for semi-implicit Euler. So the two methods take the same steps, written in two ways: Verlet stores the last position, semi-implicit Euler the velocity. `test_solvers` checks it: after one second of the demos' scene the two cloths are $8·10^{-12}$ m apart in double precision, which is rounding only. (The 0.1 demos, in float, end 2 mm apart, as rounding is amplified by the contact with the ellipsoid.)

Storing the velocity is simpler when the velocity is needed: for damping, for friction and for contact, where the part of the velocity into a surface is removed.

## Stability

The stiffest mode of the cloth behaves like a damped spring, $x'' = -d \cdot x' - \omega^2 \cdot x$, with $d$ and $\omega^2$ the largest damping and stiffness rates of the springs per unit mass (`opencloth::MaxSpringRates`). One semi-implicit step maps (x, v) to

$$
\begin{aligned}
v' &= (1 - h \cdot d) \cdot v - h \cdot \omega^2 \cdot x \\
x' &= x + h \cdot v'
\end{aligned}
$$

a 2 × 2 matrix with trace $2 - h \cdot d - h^2 \cdot \omega^2$ and determinant $1 - h·d$. Both eigenvalues stay inside the unit circle while

$$
h^2 \cdot \omega^2 + 2 \cdot h \cdot d \le 4, \quad \text{so} \quad h \le \frac{\sqrt{d^2 + 4 \cdot \omega^2} - d}{\omega^2}
$$

(`opencloth::SemiImplicitStableStep`, the same as `VerletStableStep`). Without damping that is $h·\omega ≤ 2$. Explicit Euler needs $h ≤ \frac{d}{\omega^2}$ for the same mode: without damping it is unstable at any step.

In the plane of h·λ used for the other methods, the mode's two roots are a pair $a \pm ib$ with $a = -h·\frac{d}{2}$ and $a^2 + b^2 = h^2·\omega^2$. The condition becomes

$$
(a - 2)^2 + b^2 \le 8, \quad a \le 0
$$

a region bounded by an arc of the circle of radius $2\sqrt2$ round $2$, and by the imaginary axis from $-2\iota$ to $2\iota$. Explicit Euler's region is the disk of radius 1 round -1, which touches the imaginary axis only at 0.

![The stability plots of semi-implicit Euler in the OpenCloth app](images/semi-implicit-stability.jpg)

"plots: stability" opens these plots in the app. On the left, the circle test of Witkin and Baraff's course notes $\mathbf{x}' = \omega \cdot (-y, x)$: explicit Euler (red) spirals out, semi-implicit Euler (purple) stays on a closed curve. Strictly, its points stay on an ellipse slightly tilted from the circle, and they leave it once $h·\omega > 2$. On the right, the regions: the cloth's stiffest mode at one substep (the white squares) is inside the purple region and outside the red disk.

For the default cloth (20 × 20 quads, 200 g/m², kd -0.25) the stiffest mode has d ≈ 480 /s and $\omega ≈ 1021 rad/s$. Semi-implicit Euler is stable from 12 substeps per 1/60 s, where explicit Euler with the same springs would need 39. "auto substeps" raises the substeps to the stable step, with a 5 % margin, when a finer or lighter cloth needs more.

Semi-implicit Euler is not unconditionally stable: very stiff springs or a very fine cloth still need small steps. For those, see implicit Euler in the [[OpenCloth App]] and [[Implicit Euler on the GPU]].

## In the code

* `core/include/opencloth/mass_spring.h`: `IntegrateSemiImplicitEuler`, `SemiImplicitStableStep`
* `demos/semi_implicit_euler/main.cpp`: the whole method in one short program
* `app/methods/explicit_euler_method.cpp`: the app's method (it shares the class with explicit Euler); `app/methods/stability_plot.h`: the plots
* `web/app/core.js`, `methods.js`, `main.js`: the same in the browser
* `core/tests/test_solvers.cpp`: against the 0.1 demo (the same to the last bit in float), against Verlet, and the stable step on a single spring

## References:

* E. Hairer, C. Lubich and G. Wanner, *Geometric Numerical Integration*, Springer, 2nd edition 2006, chapter I (the symplectic Euler method)
* A. Witkin and D. Baraff, *Physically Based Modeling*, SIGGRAPH 1997 course notes, available online, URL: https://www.cs.cmu.edu/~baraff/sigcourse/ (Accessed on 17 December 2026)

_Last modified: 17 December 2026_
