Implicit (backward) Euler takes the forces at the end of the step instead of the start, which makes it stable at any step size. For cloth it was made practical by Baraff and Witkin, **"Large Steps in Cloth Simulation"** (SIGGRAPH 1998), and it is the method of the 0.1 demo `OpenCloth_ImplicitEuler`. Since 0.2 it is in the core as `opencloth::ImplicitEuler` (`core/include/opencloth/mass_spring.h`), in `demos/implicit_euler` and in both [[OpenCloth App]]s as "Implicit Euler". The same solver in GLSL is on [[Implicit Euler on the GPU]].

## The step

Backward Euler asks for the velocity at the end of the step:

$$
\begin{aligned}
v_{n+1} &= v_n + h. \frac{f(x_{n+1}, v_{n+1})}{m} \\
x_{n+1} &= x_n + h. v_{n+1}
\end{aligned}
$$

That is a nonlinear system. Baraff and Witkin linearise the forces once about the start of the step, with $K = \frac{\partial f}{\partial x}$ and $D =  \frac{\partial f}{\partial v}$:

$$
(M - h D - h^2 K) v_{n+1} = M v_n + h f - h D v_n
$$

and solve it with conjugate gradients. The core does it matrix-free: per spring it keeps one 3 × 3 block of K and one of D, and multiplies by the matrix spring by spring. A spring's K is minus its energy's Hessian, $k_s \left( n n^\top + \left(1 - \frac{\text{rest}}{\text{len}}\right)(I - n n^\top) \right)$, with the second term dropped under compression so that the matrix stays positive definite; D is $k_d \, n n^\top$. The mouse spring is implicit too. Pinned particles keep v = 0. CG starts from the current velocities and stops at a relative residual of 0.001, or after 50 iterations.

## Large steps, and what they cost

Implicit Euler's region of stability is everything outside the disk of radius 1 round +1 in the plane of $h\lambda$: every damped or undamped spring mode is stable at any h. The demo takes one step a frame, where explicit Euler needs 48.

The price is numerical damping: an undamped spring loses a factor $\frac{1}{1 + (\omega h)^2}$ of its energy every step, so large steps make the cloth look heavier and slower than its springs say. The app uses 2 substeps rather than the demo's one step a frame, because with one step the falling cloth lands 0.15 m deep in the ellipsoid and gains energy when it is pushed out (`test_stability`). The demos follow the step with Provot's [[Strain Limiting]].

## In the app

* **substeps** (2), the CG **iterations** (at most 50) and **tolerance** (0.001).
* the springs (ks 500/500/600 N/m, kd −2), **air drag** (none), **gravity**, the mouse spring, **strain limiting**.
* **Derivatives**: the springs coloured by the size of their $\frac{df}{dx}$ or $\frac{df}{dv}$ block, and "plots" with both 3n × 3n matrices as heatmaps and the region of stability (see the [[OpenCloth App]] page).

## Checks

* `test_solvers` runs the 0.1 demo's scene for a second and compares the positions with those recorded from the demo.
* `test_interaction` checks that one step of the GPU version's CPU twin, `GridImplicitEuler`, gives `ImplicitEuler`'s velocities to 10⁻¹⁴.
* `test_stability` runs it through the drop, the drag and the release.

The same solver moves the soft springs of [[Efficient Simulation of Inextensible Cloth]], and [[Corotated FEM]] builds on its implicit step for finite elements.

## References

1. D. Baraff and A. Witkin, "Large Steps in Cloth Simulation", SIGGRAPH 1998.
2. J. R. Shewchuk, "An Introduction to the Conjugate Gradient Method Without the Agonizing Pain", 1994.
3. K.-J. Choi and H.-S. Ko, "Stable but Responsive Cloth", SIGGRAPH 2002 (compressed springs and buckling).

_Last modified: 23 December 2026_
