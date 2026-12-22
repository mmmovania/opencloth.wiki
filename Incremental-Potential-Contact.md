Incremental potential contact (IPC; Li, Ferguson, Schneider, Langlois, Zorin, Panozzo, Jiang and Kaufman, SIGGRAPH 2020) and its form for cloth and shells (C-IPC; Li, Kaufman and Jiang, SIGGRAPH 2021) make contact part of the time step itself. Every other method in OpenCloth moves the cloth first and then repairs its contacts with the [[Collision]] pass. IPC's step can never put the cloth through itself or into an obstacle: each position it tries is free of intersections. It is OpenCloth's reference for contact (#66, since 0.5), in `opencloth/ipc.h` and as method 14 of both [[OpenCloth App]]s.

## The step as a minimum

A step of implicit Euler is the minimum of the incremental potential (as in [[Vertex Block Descent]] and [[Projective Dynamics]]). IPC adds a barrier on every contact:

```
E(x) = Σ m/(2h²) |x − x̂|²  +  Σ springs ½ ks (|xa − xb| − L)²  +  κ Σ contacts b(d)
x̂ = x + h v + h² g

b(d) = −(d − d̂)² ln(d / d̂)   for d < d̂,   0 beyond
```

d is the distance between a vertex and a triangle, or between two edges, of the cloth, or between a particle and an obstacle. b is zero beyond d̂ (1 cm) and grows without bound as d goes to 0, so no minimum has two pieces of cloth touching. κ is the barrier's stiffness; 0 sets it from the masses (ten times a particle's weight at d̂/2).

## Newton's method and the line search

`IpcSolver::Step` minimises E by Newton's method:

1. **The gradient and a positive semi-definite Hessian.** Each spring's 3 × 3 block is projected to its positive part, and each contact adds κ b″(d) g gᵀ, where g is the distance's gradient. The system is solved by conjugate gradients with the diagonal as preconditioner.
2. **A step that cannot cross.** Along the Newton direction p, a pair's distance can fall by at most the largest motion of a vertex of one side relative to one of the other. The step is at most 0.9 d over that, so every trial position keeps every pair at least a tenth of its distance apart. This bound holds whatever the closest points do, so the start being free of intersections is enough.
3. **Backtracking** until the energy falls.

Newton stops when no particle would move faster than 1 mm/s more. Pinned and held particles stay where they are put: the twisted ribbon's turning ends are moved before each step.

## Friction

IPC's friction is lagged. Each contact found at the step's start keeps its normal force λ = κ|b′(d)| and its normal for the step, and adds μλ f₀(|u|) to E. u is the contact's tangential motion over the step relative to the obstacle's surface (a spinning sphere's surface moves at ω × r). f₀ is a smoothed |u|: quadratic below ε_v h, so a slow contact sticks like a stiff spring, and |u| beyond, sliding with Coulomb's force μλ. Its Hessian is μλ f₁′ along the slide and μλ f₁/|u| across it. Taking f₁/|u| along the slide too made a sliding contact look stiff and doubled Newton's iterations.

`self_friction` (0.3) acts between the layers, `ground_friction` and each obstacle's `friction` on the obstacles, and `epsilon_v` (1 mm/s) is the speed below which a contact sticks.

## Obstacles and thickness

The barrier keeps the cloth off:
* the ground;
* spheres (`IpcSphere`, with a spin ω and friction);
* ellipsoids (`IpcEllipsoid`): the first-order distance (|q| − r)/|∇|, exact for a sphere and close near any ellipsoid's surface, where the barrier acts;
* one still triangle mesh (`SetMesh`): the funnel, the table. A tree over its triangles finds those within d̂ of each particle, and the line search bounds the step by the distance to the triangles near the particle's path.

Only the torus, a distance field, is pushed out after the step in the app.

`thickness` is C-IPC's offset: two pieces of the cloth are kept at least that far apart, and the barrier acts on their distance less it. Without it they rest about d̂/2 apart; with 2 cm, a sheet dropped onto another rests 2.7 cm above it. It can be at most the gap between non-neighbouring triangles at rest less d̂: a vertex is about 0.7 of the spacing from the nearest triangle that is not its own.

## How well it does

`core/tests/test_ipc.cpp`:

| Test | Result |
|---|---|
| a sheet falls onto the ground | comes to rest above it, never below |
| a sheet falls onto another on the ground, and onto a sphere | no crossings at any step, every distance stays positive |
| a sheet sent sliding at 1 m/s, μ 0.5 | stops after 0.093 m (v²/(2μg) = 0.102 m); without friction it slides 1 m |
| a sphere spinning at 2 rad/s under a draped sheet | turns the sheet's corner 104° of its 115° in a second |
| a box mesh and an ellipsoid | the sheet rests 9 mm and 7 mm above them, never inside |
| thickness 2 cm | the upper sheet rests 2.7 cm above the lower |

In the [[Contact Benchmarks]] its cloth never crosses itself, needs no impact zones and goes into no obstacle; it ends the twisted ribbon 7.1 % stretched (the force-based methods with the collision pass 7.4 to 14 %), keeps it a clean twisted rope after 16 s of turning, and is the one method whose cloth turns all the way with the spinning sphere (1031° of 1031°).

## Cost

In the [[Contact Benchmarks]] (2 substeps, double precision, one core): 17 ms per 1/60 s frame on the drape, 24 on the funnel, 41 on the twisted ribbon and 68 on the rotating sphere, where the friction with the spinning sphere takes more Newton iterations: about what the force-based methods cost with the collision pass, and less than most position-based ones. The time goes into the proximity tests and the conjugate gradients. These changes made it about twice as fast (the drape 79 → 22 ms, the twisted ribbon 36 → 22 ms):
* the line search's bound uses the pair's relative motion, not the sum of its sides' speeds;
* the trial positions reuse the candidate pairs found once over the whole motion;
* the Hessian's parts are worked out once per Newton iteration;
* a sliding contact's friction has no stiffness along its slide.

## In OpenCloth

| | |
|---|---|
| core | `opencloth/ipc.h`, `core/src/ipc.cpp`: `IpcSolver`, `IpcSphere`, `IpcEllipsoid`, `IpcStats` |
| tests | `core/tests/test_ipc.cpp`; `bench_solvers` runs it in parts A and D ([[Solver Comparison]]) and E ([[Contact Benchmarks]], without the collision pass) |
| C++ app | method 14, IPC: 2 substeps; d̂, κ, tolerance, thickness, friction between layers and the stick speed in its panel, with the Newton and CG iterations, the contacts and the closest distance. It runs the 0.1 scene, the still shapes and the five contact scenes. The collision pass is off for it: its contacts are its own. |
| browser | method 14 of the web app, the same panel: `web/app/ipc.js` (`IpcSolver`), checked by `web/app/test_ipc.mjs` with the C++ test's numbers (0.094 m slide, 105° turn, 2.7 cm with a 2 cm thickness); about 50 ms a frame on the twisted ribbon |

## References

* M. Li, Z. Ferguson, T. Schneider, T. Langlois, D. Zorin, D. Panozzo, C. Jiang and D. M. Kaufman, "Incremental Potential Contact: Intersection- and Inversion-free, Large-Deformation Dynamics", ACM Transactions on Graphics 39(4) (SIGGRAPH 2020).
* M. Li, D. M. Kaufman and C. Jiang, "Codimensional Incremental Potential Contact", ACM Transactions on Graphics 40(4) (SIGGRAPH 2021).

_Last modified: 22 December 2026_
