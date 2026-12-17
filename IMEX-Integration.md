`OpenCloth_IMEX` implements the implicit-explicit method of Desbrun, Schröder and Barr, [Interactive Animation of Structured Deformable Objects](http://www.multires.caltech.edu/pubs/GI99.pdf) (Graphics Interface 1999).

Explicit methods are cheap but need tiny time steps with stiff springs. Implicit methods are stable at large steps but must solve a large linear system every step. IMEX sits in between: it treats the **linear** part of the spring forces implicitly, with a matrix that is computed once at start-up, and fixes the error this introduces with a cheap **corrector**.

The first IMEX version in OpenCloth was fundamentally flawed (thanks to Saggita for spotting it), and it was later rewritten from the paper. The rewrite still had errors, so release 0.1 rewrote the method again with the help of Claude. This page describes the current code.

## The filter matrix W

Linearising the spring forces gives a matrix H (the paper calls it the Hessian). For every spring (a, b) with stiffness k:

```
H[a][a] -= k     H[b][b] -= k
H[a][b] += k     H[b][a] += k
```

H only has entries where particles are connected by a spring. Like the paper, OpenCloth stores one N×N matrix for the N particles, not a 3N×3N one, because the linearised spring force acts the same way in x, y and z.

One implicit Euler step of this linear system is

```
v(t+h) - v(t) = (I - h²/m · H)⁻¹ · F · h/m
```

so the implicit step amounts to filtering the forces with `W = (I - h²/m · H)⁻¹`. W depends only on the springs and the substep h, so it is built and inverted once at start-up (`BuildIMEXFilter`, Gauss-Jordan elimination; `I - h²/m·H` is symmetric positive definite, so no pivoting is needed):

```cpp
// A = I - h^2/m * H
const float c = h * h / mass;
for each spring (a, b) with stiffness Ks:
    A[a][a] += c * Ks;   A[b][b] += c * Ks;
    A[a][b] -= c * Ks;   A[b][a] -= c * Ks;
W = inverse(A);
```

W is dense: every particle's filtered force depends on the forces at all other particles. This is what spreads a force across the whole cloth in one step, but it also makes the predictor O(N²) per substep.

## Predictor

The full forces F (gravity, damping and the complete non-linear spring forces) are filtered with W, and the filtered force updates the velocity:

```cpp
for each free particle i:
    F_predicted[i] = sum over j of W[i][j] * F[j];
    V[i] += F_predicted[i] * (h / mass);   // the filtered force only, not F + F_predicted
```

The earlier version added `F + F_filtered` and skipped the diagonal of W, which counted the forces twice.

## Corrector

Filtering with W is exact only for the linear part of the forces. For a rotating cloth, it adds a spurious rotation: the filtered forces carry angular momentum that the true forces do not have. The corrector measures this extra angular momentum around the centre of mass and removes it as a rigid rotation:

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

## Reference

M. Desbrun, P. Schröder and A. Barr, [Interactive Animation of Structured Deformable Objects](http://www.multires.caltech.edu/pubs/GI99.pdf), Graphics Interface 1999.

_Last modified: 17 December 2026_
