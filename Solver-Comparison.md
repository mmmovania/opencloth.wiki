OpenCloth has eighteen CPU cloth methods and variants on one core, so they can be compared on the same scenes, with the same collision code and the same measurements. `bench_solvers` (`core/tests/bench_solvers.cpp`, #60) runs four comparisons and prints them as tables; `tools/plot_solver_comparison.py` draws two of them. In both apps the Timing window also has a **Stretch** tab next to the time per frame: the largest stretch of a warp or weft edge after every frame, and every method's mean side by side.

```
cmake -S core -B build-core -DOPENCLOTH_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-core --config Release --target bench_solvers
build-core/bench_solvers --csv out          # about 3 minutes; --quick for a short run
python3 tools/plot_solver_comparison.py out   # out/comparison-accuracy.png, out/comparison-stretch.png
```

The numbers below are from one run on a 2-core cloud machine (double precision, GCC, Release). Absolute times will differ on yours, but the ratios between methods hold. Parts A and D were run again on 22 December 2026, for IPC (#66) and IMEX's damping, now applied exactly per spring (its row of A on 23 December; [[IMEX Integration]]); that machine was about 30 % slower than the one of B, C and the plots, which are from the 0.45 run and have no IPC.

## A. The apps' defaults

Every CPU cloth method as the apps start it, on their scene: the 4 m cloth of 20 × 20 quads, held at two corners, falls onto the ellipsoid for 10 s. Each method has its own springs, damping, stiffness or constraints, exactly as in the apps, so this compares what you get out of the box, not one material.

| Method | ms per frame | Largest warp/weft stretch at the end | Kinetic energy at the end (J) |
|---|---|---|---|
| explicit Euler | 1.33 | 4.83 % | 0.000 |
| midpoint (RK2) | 2.53 | 4.81 % | 0.000 |
| Runge-Kutta (RK4) | 4.70 | 4.81 % | 0.000 |
| semi-implicit Euler | 0.67 | 4.78 % | 0.000 |
| Verlet | 0.70 | 4.54 % | 0.000 |
| implicit Euler | 1.25 | 4.75 % | 0.059 |
| IMEX | 0.87 | 4.77 % | 0.019 |
| corotated FEM | 1.91 | 5.14 % | 0.001 |
| PBD | 0.48 | 19.33 % | 0.000 |
| XPBD | 1.35 | 4.86 % | 0.016 |
| SBD | 1.68 | 31.55 % | 0.000 |
| VBD | 4.78 | 4.66 % | 0.032 |
| VBD (StVK) | 26.99 | 4.79 % | 0.010 |
| AVBD | 8.39 | 0.40 % | 0.033 |
| PD | 2.03 | 4.51 % | 0.019 |
| PD (strain) | 4.25 | 6.07 % | 0.022 |
| ESIC | 7.94 | 0.17 % | 0.060 |
| IPC | 13.78 | 4.92 % | 0.103 |

* Every method settles (the cloth's initial energy is 157 J).
* The methods on the mass-spring springs (ks 500/500/600 N/m) agree on the stretch, about 4.5 to 5 %: the springs set it, not the solver.
* PBD and SBD at their default 10 iterations stretch the cloth 19 % and 32 %: position-based constraints are as stiff as their iterations make them (see C).
* AVBD and ESIC hold the cloth inextensible, 0.4 % and 0.17 %, at about 8 ms a frame.
* IPC ([[Incremental Potential Contact]]), on the same springs, stretches as they do (4.9 %) at 14 ms a frame, the price of its barrier on the ellipsoid and the ground and of its Newton iterations; it is built for contact, where the [[Contact Benchmarks]] compare it.

## B. Same springs, same equation

The ten methods built on springs, all given the **same** undamped springs (ks 500/500/600 N/m), no air drag and no strain limiting, so that they all solve one ordinary differential equation. The cloth hangs from two corners, with no ellipsoid. After 1 s of its fall, its positions are compared with RK4 at 400 substeps (RK4 at 200 substeps is 5·10⁻¹¹ m from it, so the reference is exact for this purpose). Each method runs at several substeps, so the plot shows the error a time budget buys.

![Error after 1 s against the time per frame, for the explicit integrators, the implicit ones and the constraint and optimisation solvers](images/comparison-accuracy.png)

| Method | Cheapest run | Most expensive run |
|---|---|---|
| explicit Euler | 400 substeps: 5.7 ms, 2.8·10⁻³ m | 6400: 91 ms, 1.4·10⁻⁴ m |
| midpoint (RK2) | 25 substeps: blew up | 200: 5.9 ms, 5.6·10⁻⁶ m |
| Runge-Kutta (RK4) | 10 substeps: 0.64 ms, 1.0·10⁻⁵ m | 80: 5.3 ms, 2.3·10⁻⁹ m |
| semi-implicit Euler, Verlet | 10 substeps: 0.14 ms, 5.4·10⁻³ m | 160: 2.4 ms, 3.3·10⁻⁴ m |
| implicit Euler | 1 substep: 0.79 ms, 0.25 m | 32: 3.6 ms, 9.6·10⁻² m |
| implicit Euler, CG to 10⁻⁸ | 1 substep: 2.3 ms, 0.25 m | 32: 7.5 ms, 1.6·10⁻² m |
| IMEX | 2 substeps: 0.15 ms, 0.29 m | 32: 2.5 ms, 2.1·10⁻² m |
| XPBD, 2 iterations | 5 substeps: 0.47 ms, 5.8·10⁻² m | 80: 7.7 ms, 7.4·10⁻³ m |
| VBD, 2 iterations | 5 substeps: 1.6 ms, 0.56 m | 80: 20 ms, 7.4·10⁻³ m |
| PD, 2 iterations | 5 substeps: 0.70 ms, 0.12 m | 80: 12 ms, 7.5·10⁻³ m |

What the plot shows:

* **On soft springs, explicit integrators win per millisecond.** RK4 at 10 substeps (0.64 ms) is about 700 times more accurate than the best implicit run measured (7.7 ms or more). Semi-implicit Euler (and Verlet, which takes the same steps) is the cheapest run of all, at 0.14 ms.
* **Explicit Euler cannot run undamped springs.** It adds energy at every step, at any step size: it needs 400 substeps just to survive one second, and in the long run it blows up anyway. Midpoint blows up at 25 substeps.
* **The implicit methods pay for their stability in accuracy.** Implicit Euler damps every spring mode by 1/(1 + (ωh)²) a step, and so do XPBD, VBD and PD, which solve its step. They converge only slowly, to first order. At 80 substeps (about 8 to 20 ms), XPBD, VBD and PD are about as accurate as semi-implicit Euler at 10 substeps (0.14 ms): the same answer for 50 to 140 times the cost.
* **The apps' implicit Euler hits a floor.** Its conjugate gradients stop at a relative residual of 0.001, and from 8 substeps on, more substeps do not help (6·10⁻² m, then 9.6·10⁻² m). Solved to 10⁻⁸, the error keeps falling, to 1.6·10⁻² m at 32 substeps.
* **VBD needs its substeps.** With 2 iterations a substep its Gauss–Seidel sweeps are far from converged at 5 or 10 substeps, so the cloth acts soft (0.56 m and 0.14 m off). From 20 substeps it matches XPBD and PD.

Why use an implicit method at all? For stability, not accuracy. B uses soft springs on a coarse cloth, where the explicit methods are stable at a few substeps. Make the springs stiffer, the particles lighter (D) or add damping, and the explicit methods need many more substeps (see [[Explicit Euler]] and [[Semi-Implicit Euler]]). Implicit Euler, XPBD, VBD and PD stay stable at any step.

## C. Stretch against cost

The methods that hold the cloth (nearly) inextensible, on the hanging cloth: the largest stretch of a warp or weft edge over the third second, against the time per frame, as their iterations, substeps or tolerance change.

![Stretch against time per frame for PBD, SBD, AVBD and ESIC](images/comparison-stretch.png)

| Method | Setting | ms per frame | Largest stretch |
|---|---|---|---|
| PBD | 10 / 100 iterations | 0.35 / 3.4 | 22 % / 2.2 % |
| SBD | 10 / 100 iterations | 1.2 / 12 | 36 % / 3.8 % |
| AVBD | 10 / 20 / 40 substeps of 2 | 2.7 / 5.2 / 10 | 7.3 % / 1.2 % / 0.46 % |
| ESIC | tolerance 10 % / 1 % / 0.1 % / 0.01 % | 3.0 / 3.3 / 5.4 / 15 | 9.9 % / 0.88 % / 0.09 % / 0.01 % |
| XPBD, for scale | 10 / 40 substeps of 2 | 0.93 / 3.7 | 17 % / 21 % |

* **PBD and SBD** converge only linearly: each tenfold increase in iterations cuts the stretch about tenfold. PBD needs more than 100 iterations to get under 2 %.
* **AVBD** reaches 1.2 % at its default 20 substeps, and halves it at twice the cost.
* **ESIC** is the cheapest way to a cloth that does not stretch: under 1 % at 3.3 ms and under 0.1 % at 5.4 ms. Its Newton iterations converge quadratically: going from 10 % to 1 % costs 10 % more time, and 0.01 % about three times as much as 0.1 %.
* **XPBD's** springs are soft (500 N/m): swinging, they stretch about 20 %. The better converged run (40 substeps) is closer to the springs' own stretch, so it stretches more.

## D. Resolution

The hanging cloth at 10, 20 and 40 quads per side, the same 4 m and 200 g/m² (so lighter particles), with the apps' defaults, for 2 s. The explicit methods take the substeps their springs need to be stable, as the apps' auto substeps do.

| Method | 10 × 10 | 20 × 20 | 40 × 40 | 10 → 40 |
|---|---|---|---|---|
| explicit Euler | 0.32 | 1.36 | 6.42 | × 20 |
| midpoint (RK2) | 0.52 | 2.22 | 11.6 | × 22 |
| Runge-Kutta (RK4) | 1.24 | 4.57 | 23.8 | × 19 |
| semi-implicit Euler | 0.16 | 0.61 | 3.11 | × 19 |
| Verlet | 0.17 | 0.67 | 3.18 | × 19 |
| implicit Euler | 0.20 | 1.24 | 8.99 | × 45 |
| IMEX | 0.19 | 0.89 | 6.20 | × 33 |
| corotated FEM | 0.42 | 2.06 | 11.3 | × 27 |
| PBD | 0.11 | 0.55 | 2.06 | × 19 |
| XPBD | 0.32 | 1.30 | 5.67 | × 18 |
| SBD | 0.41 | 1.67 | 7.03 | × 17 |
| VBD | 1.13 | 4.86 | 18.8 | × 17 |
| VBD (StVK) | 6.49 | 25.8 | 102 | × 16 |
| AVBD | 1.72 | 7.29 | 28.7 | × 17 |
| PD | 0.39 | 1.86 | 12.2 | × 31 |
| PD (strain) | 0.87 | 3.83 | 20.1 | × 23 |
| ESIC | 0.77 | 6.96 | 273 | × 354 |
| IPC | 1.79 | 12.9 | 100.0 | × 56 |

The 40 × 40 cloth has 16 times the particles of the 10 × 10 one.

* **Linear in the particles:** PBD, XPBD, SBD, VBD and AVBD, whose iterations each touch every constraint once (× 17 to × 19).
* **Explicit methods:** slightly worse (× 20), as the lighter particles need more substeps.
* **Implicit Euler:** its conjugate gradients take more iterations on a finer cloth (× 45).
* **The banded factorizations:** the bandwidth grows with the grid's side, so factoring costs rows × bandwidth² and a solve rows × bandwidth. PD and IMEX factor once and then pay for the solves (× 31 and × 33).
* **IPC:** its conjugate gradients and its contact pairs both grow, and its Newton steps per frame with them (× 56).
* **ESIC** factors its matrix at every projection step (× 354). It is the cheapest inextensible cloth at 20 × 20 and the most expensive method at 40 × 40. A sparse factorization with a fill-reducing order, or conjugate gradients on its positive definite system, would scale better.

## Choosing a method

| You want | Take | Because |
|---|---|---|
| the cheapest cloth that looks right | PBD, or semi-implicit Euler (Verlet) | 0.35 to 0.5 ms a frame at 20 × 20 |
| the springs' own behaviour, accurately | RK4, or semi-implicit Euler with enough substeps | the most accurate per millisecond while they are stable |
| stability whatever the stiffness or step | XPBD (cheapest), PD, VBD or implicit Euler | they solve implicit Euler's step; accuracy grows slowly with substeps |
| a cloth that does not stretch | ESIC at 20 × 20 (measured), AVBD on finer cloth | ESIC converges quadratically, but its direct solve grows fast with resolution |
| anisotropic or area-preserving behaviour | SBD | a stiffness per strain mode |
| finite element materials | corotated FEM, VBD (StVK), PD (strain) | membranes from Young's modulus and Poisson's ratio |

The pages of each method explain why: [[Explicit Euler]], [[Semi-Implicit Euler]], [[Implicit Euler]], [[IMEX Integration]], [[Corotated FEM]], [[Verlet and PBD]], [[XPBD]], [[Strain Based Dynamics]], [[Vertex Block Descent]], [[Augmented Vertex Block Descent]], [[Projective Dynamics]] and [[Efficient Simulation of Inextensible Cloth]].

_Last modified: 23 December 2026_
