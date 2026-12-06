# Units and Time Stepping

Since release 0.1 all demos use SI units and the same time stepping scheme, so their parameters can be compared with each other and with the literature.

## Units

| Quantity | Unit | Typical value in the mass-spring demos |
|---|---|---|
| Length | m | the cloth is 4 m × 4 m |
| Mass | kg | 0.01 kg per particle |
| Gravity | m/s² | (0, -9.81, 0) |
| Spring stiffness Ks | N/m | 500 (structural, shear), 600 (bend) |
| Spring damping Kd | N·s/m | between -0.25 and -2 (negative = damping, see below) |
| Time step | s | 1/60 per step, split into substeps |

Gravity is an **acceleration**, so it enters the force as `gravity * mass`:

```cpp
F[i] = gravity * mass + DEFAULT_DAMPING * V[i];
```

Older versions added `gravity` directly to the force with mass 1 and g = -0.00981. That has the same ratio of weight to stiffness, so the cloth sagged the same amount, but everything moved about 30 times slower than real time.

### Spring force

Every spring between particles p1 and p2 applies

```cpp
glm::vec3 deltaP = X[p1] - X[p2];
glm::vec3 deltaV = V[p1] - V[p2];
float dist = glm::length(deltaP);
float leftTerm  = -Ks * (dist - rest_length);             // Hooke's law
float rightTerm =  Kd * glm::dot(deltaV, deltaP) / dist;  // damping along the spring
glm::vec3 springForce = (leftTerm + rightTerm) * glm::normalize(deltaP);
F[p1] += springForce;
F[p2] -= springForce;
```

Kd is stored as a negative number because it multiplies the rate of stretching directly. A useful measure is the damping ratio of one spring, `|Kd| / (2·sqrt(Ks·m))`: with Ks = 500 and m = 0.01 the critical value is |Kd| ≈ 4.5, so Kd = -0.25 is lightly damped and Kd = -2 is about half critical.

## Fixed time step

Every demo advances the simulation in fixed steps of 1/60 s, independent of the frame rate. Each frame adds the real elapsed time to an accumulator and takes as many fixed steps as fit:

```cpp
accumulator += frameTimeQP / 1000.0f;      // milliseconds -> seconds
if (accumulator > 5 * timeStep)
    accumulator = 5 * timeStep;            // after a slow frame catch up by at most 5 steps
while (accumulator >= timeStep) {
    StepPhysics(timeStep);
    accumulator -= timeStep;
}
```

The cap stops a long pause (a breakpoint, dragging the window) from triggering hundreds of steps at once.

## Substeps

Explicit integrators are only conditionally stable: the step h must be small compared with the period of the stiffest spring, roughly `h < 2 / ω` with `ω = sqrt(k_eff / m)`. With real stiffness values and 0.01 kg particles, a 1/60 s step is far too large. `StepPhysics` therefore splits each step into `SUBSTEPS` smaller ones:

```cpp
void StepPhysics(float dt) {
    float h = dt / SUBSTEPS;
    for (int s = 0; s < SUBSTEPS; s++) {
        ComputeForces();
        Integrate(h);
        EllipsoidCollision();
        ApplyProvotDynamicInverse(h);
    }
}
```

| Demo | Substeps per 1/60 s |
|---|---|
| Explicit Euler (and the textured and wind variants) | 16 |
| Semi-implicit Euler | 8 |
| Verlet | 8 |
| Verlet on the GPU (GLSL, CUDA, OpenCL and their CPU modes, 64×64 grid) | 16 |
| IMEX | 8 (it is stable with fewer, but smaller steps give a smoother drape) |
| Meshless FEM | 10 |
| Implicit Euler | none: unconditionally stable |
| Position based dynamics | none: positions are projected onto the constraints |

Raising Ks, lowering the particle mass or making the grid finer shortens the stiffest period, so those changes may need more substeps. A symptom of too few substeps is jitter that never settles or a cloth that explodes within a second.
