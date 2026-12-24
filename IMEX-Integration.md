`OpenCloth_IMEX` implements the implicit-explicit method of Desbrun, Schröder and Barr, [Interactive Animation of Structured Deformable Objects](http://www.multires.caltech.edu/pubs/GI99.pdf) (Graphics Interface 1999).

Explicit methods are cheap but need tiny time steps with stiff springs. Implicit methods are stable at large steps but must solve a large linear system every step. IMEX sits in between: it treats the **linear** part of the spring forces implicitly, with a matrix that is computed once at start-up, and fixes the error this introduces with a cheap **corrector**.

The first IMEX version in OpenCloth was fundamentally flawed (thanks to Saggita for spotting it), and it was later rewritten from the paper. The rewrite still had errors, so release 0.1 rewrote the method again with the help of Claude. This page describes the current code.

## The filter matrix W

Linearising the spring forces gives a matrix H (the paper calls it the Hessian). For every spring (a, b) with stiffness k:

$$
\begin{array}{l@{\qquad\qquad}l}
H[a][a] \mathrel{{-}{=}} k & H[b][b] \mathrel{{-}{=}} k \cr
H[a][b] \mathrel{{+}{=}} k & H[b][a] \mathrel{{+}{=}} k
\end{array}
$$

H only has entries where particles are connected by a spring. Like the paper, OpenCloth stores one N×N matrix for the N particles, not a 3N×3N one, because the linearised spring force acts the same way in x, y and z.

One implicit Euler step of this linear system is

$$
v(t+h) - v(t) = \left(I - \frac{h^2}{m} \cdot H\right)^{-1} \cdot F \cdot \frac{h}{m}
$$

so the implicit step amounts to filtering the forces with $W = \left(I - \frac{h^2}{m} \cdot H\right)^{-1}$. $W$ depends only on the springs and the substep $h$, so it is built and inverted once at start-up (`BuildIMEXFilter`, Gauss-Jordan elimination; $I - \frac{h^2}{m} \cdot H$ is symmetric positive definite, so no pivoting is needed):

```cpp
// A = I - h^2/m * H
const float c = h * h / mass;
for each spring (a, b) with stiffness Ks:
    A[a][a] += c * Ks;   A[b][b] += c * Ks;
    A[a][b] -= c * Ks;   A[b][a] -= c * Ks;
W = inverse(A);
```

$W$ is dense: every particle's filtered force depends on the forces at all other particles. This is what spreads a force across the whole cloth in one step, but it also makes the predictor $O(N^2)$ per substep.

## Predictor

The full forces F (gravity, damping and the complete non-linear spring forces) are filtered with W, and the filtered force updates the velocity:

```cpp
for each free particle i:
    F_predicted[i] = sum over j of W[i][j] * F[j];
    V[i] += F_predicted[i] * (h / mass);   // the filtered force only, not F + F_predicted
```

The earlier version added `F + F_filtered` and skipped the diagonal of W, which counted the forces twice.

## Corrector

Filtering with $W$ is exact only for the linear part of the forces. For a rotating cloth, it adds a spurious rotation: the filtered forces carry angular momentum that the true forces do not have. The corrector measures this extra angular momentum around the centre of mass and removes it as a rigid rotation:

```cpp
Xg = centre of mass of all particles
dL = sum over free i of  cross(X[i] - Xg, (F_predicted[i] - F[i]) * h)   // extra angular momentum
I  = sum over free i of  mass * (|r|² · Identity - r ⊗ r),  r = X[i] - Xg   // inertia tensor
w  = inverse(I) * dL                                                        // spurious angular velocity
for each free particle i:
    V[i] -= cross(w, X[i] - Xg);
    X[i] += h * V[i];
```

## Spring force

The paper uses `F = -Ks·(dist - rest)·dir - Ks·deltaV·h`, which damps far too strongly. OpenCloth uses the same spring and damping force as the other mass-spring demos:

```cpp
float leftTerm  = -Ks * (dist - rest_length);
float rightTerm =  Kd * glm::dot(deltaV, deltaP) / dist;
glm::vec3 springForce = (leftTerm + rightTerm) * glm::normalize(deltaP);
```

with Kd = -2 (about half the critical damping of a single spring; see [[Units and Time Stepping]]). With lighter damping, the cloth keeps vibrating.

## One step

```cpp
void StepPhysics(float dt) {
    float h = dt / SUBSTEPS;                 // SUBSTEPS = 8
    for (int s = 0; s < SUBSTEPS; s++) {
        ComputeForces();
        IntegrateIMEX(h);                    // predictor + corrector
        EllipsoidCollision();
        ApplyProvotDynamicInverse(h);
    }
}
```

IMEX stays stable with fewer substeps, but because it approximates the implicit step, large steps make the cloth crumple and look sluggish. Eight substeps per 1/60 s give a smooth drape.

## On the core (since 0.4)

IMEX is in the core as `opencloth::Imex` (`core/include/opencloth/imex.h`), in `demos/imex`, and in both [[OpenCloth App]]s as "IMEX", with the defaults of the 0.1 demo: 8 substeps, Kd = -2, air drag -1.25 /s and Provot's [[Strain Limiting]]. The predictor and the corrector are the ones above. One thing changed: how the filter is applied.

**A banded factorization instead of the inverse.** The 0.1 demo inverts $A = M + h^2 \cdot L$ once and multiplies the forces by the dense inverse $W$ every substep: $N^2$ multiply-adds per coordinate. The core keeps A and factors it once as $L \cdot L^\top \quad \text{(Cholesky)}$, then solves $A·x = F$ with two triangular solves. A grid cloth numbers its particles row by row, and every spring joins particles at most two rows apart (the bending springs), so $A$ is zero further than $b = 2·(nx + 1)$ from the diagonal, and so is its Cholesky factor. A solve then costs about $2·N·b$ instead of $N^2$:

| Cloth | N | b | dense W·F | banded solve | ratio |
|---|---|---|---|---|---|
| 20 × 20 quads | 441 | 42 | 194 481 | 37 044 | 5 |
| 40 × 40 quads | 1 681 | 82 | 2 825 761 | 275 684 | 10 |
| 60 × 60 quads | 3 721 | 122 | 13 845 841 | 907 924 | 15 |

(per coordinate and substep; storage shrinks the same way). `opencloth::BandedCholesky` (`banded_cholesky.h`) does it, and Projective Dynamics will use it too. The filter is built again only when the substep, the cloth or the springs' stiffness changes.

The result is the same up to rounding: after one second of the demos' scene the core is within 7 µm of the 0.1 demo in double precision and 2.5 µm in float (`test_solvers`).

**The corrector, tested.** With the corrector the cloth's angular momentum changes by exactly h times the torque of the true forces. `test_solvers` checks it on a crumpled, stretched cloth: with the corrector the change is off by $3·10^{-15}$ (rounding), without it by 70 %. The app has the corrector as a switch, "angular momentum correction", and shows the rotation it removed in the last substep. The effect grows with the step. A stretched cloth spinning freely in space (no gravity, no pins, no air drag) keeps its angular momentum to $5·10^{-5}$ without the corrector at 8 substeps a frame, but gains 1.3 % in the first second at one step a frame. With the corrector it stays exact at both.

## Contact and large deformation (0.5)

The [[Contact Benchmarks]]' twisted ribbon and funnel found two flaws, fixed in the core and both apps, and a limit of the method itself.

* **Pinned particles in the filter.** The 0.1 demo builds A from every spring, so a pinned particle was free in the filter: part of each filtered force went to particles that cannot move, and their neighbours were held only about half as firmly as they should be. Now a pinned particle has no off-diagonal entry and its springs sit on the free particle's diagonal in full; the filter is built again when the pinned set changes.

* **The springs' damping.** The demo filters the stiffness only and takes the damping explicitly, in the forces. That is stable while $\frac{k_d \cdot h}{m}$ is small; the ribbon's particles weigh 0.06 to 0.25 g, and with kd = 2 the damping blew up within a frame. `implicit_damping` (on; "implicit damping" in the apps) takes the damping out of the forces and applies it to each spring exactly, on the step's start velocities: the ends' relative velocity along the spring decays by $\exp\left(-k_d \cdot h \left(\frac{1}{m_a} + \frac{1}{m_b}\right)\right)$, one spring after another. Each change slows only its spring's stretching, keeps the momentum and the angular momentum, and cannot add energy: stable for any kd, h and mass. Two other ways failed: the damping in the filter, $A = M + h^2 \cdot L + h \cdot D$, was stable but the same in every direction, and damped the cloth's folding and sliding too (the funnel's cloth stayed in the cone); applied after the filtered step, it took back the springs' pull of that step as well, and the ribbon stretched 450 %. Off, IMEX reproduces the 0.1 demo (`test_solvers`).

* **The corrector assumes a free cloth.** Its angular momentum is conserved only without pins and obstacles; in the contact scenes the held ends drive a rotation, and the corrector removed it (the ribbon ballooned at one end). The apps turn it off in the contact scenes and on in the 0.1 scene.

The limit is the method's: L is the rest shape's Laplacian, factored once and the same in every direction, while a spring pulls only along itself, so the filter treats folding like stretching. How much it smooths goes with $\frac{h^2 \cdot k_s}{m}$: about 0.2 for the 0.1 demo's heavy cloth at eight substeps, about 10 for the contact scenes' light ones, where it smoothed the folding away and the funnel's cloth stood in the cone stiff as a card even without damping. The apps give IMEX 16 substeps in the contact scenes (8 in the 0.1 scene), as implicit Euler; with them and the exact damping it passes every contact scene with no crossings and no impact zones (the twisted ribbon 10.6 % stretched, all the funnel's cloth through its neck). Once the cloth has turned far from its rest shape the filter still smooths the forces a little the wrong way; building the matrix from the current spring directions each step is implicit Euler. IMEX is fast and stable, less accurate under large deformation.

## Reference

M. Desbrun, P. Schröder and A. Barr, [Interactive Animation of Structured Deformable Objects](http://www.multires.caltech.edu/pubs/GI99.pdf), Graphics Interface 1999.

On the GPU, with the filter solved by conjugate gradients: [[IMEX on the GPU]].

_Last modified: 24 December 2026_
