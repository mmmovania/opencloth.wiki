Since release 0.1 all demos use SI units and the same time stepping scheme, so their parameters can be compared with each other and with the literature.

## Units

| Quantity | Unit | Typical value in the mass-spring demos |
|---|---|---|
| Length | m | the cloth is 4 m × 4 m |
| Mass | kg | from the fabric weight: 200 gsm gives 3.2 kg for the whole cloth, 8 g per interior particle (see below) |
| Gravity | m/s² | (0, -9.81, 0) |
| Spring stiffness Ks | N/m | 500 (structural, shear), 600 (bend) |
| Spring damping Kd | N·s/m | between -0.25 and -2 (negative = damping, see below) |
| Time step | s | 1/60 per step, split into substeps |
| Air damping | 1/s | 1.25 per kg of cloth |

Gravity is an **acceleration**, so it enters the force as `gravity * M[i]`, where `M[i]` is the mass of particle i:

```cpp
F[i] = gravity * M[i] + DEFAULT_DAMPING * M[i] * V[i];
```

Air drag on cloth grows with the area that moves through the air, and so does the mass, so the air damping is scaled by the mass too. Every particle then slows down at the same rate (1.25 per second), whatever its mass.

Older versions added `gravity` directly to the force with mass 1 and g = -0.00981. That has the same ratio of weight to stiffness, so the cloth sagged the same amount, but everything moved about 30 times slower than real time.

## Fabric weight (gsm)

Real fabric is specified by its weight per area in **gsm**, grams per square metre. Every cloth demo sets it at the top of `main.cpp`:

```cpp
const float FABRIC_GSM = 200.0f;
```

| Fabric | Typical gsm |
|---|---|
| silk, light shirting | about 100 |
| T-shirt jersey | about 150 |
| medium cotton, poplin (the default) | about 200 |
| canvas, denim | 300 and more |

The 4 m × 4 m cloth at 200 gsm weighs 0.2 kg/m² × 16 m² = 3.2 kg. `ComputeMasses()` spreads that over the particles as **lumped masses**: every quad of the grid gives a quarter of its mass to each of its four corners.

```cpp
const float density = FABRIC_GSM / 1000.0f;                  // kg/m^2
const float quad_mass = density * (fullsize / numX) * (fullsize / numY);
for (int j = 0; j < numY; j++)
    for (int i = 0; i < numX; i++) {
        int i0 = j * (numX + 1) + i;
        M[i0] += 0.25f * quad_mass;           M[i0 + 1] += 0.25f * quad_mass;
        M[i0 + numX + 1] += 0.25f * quad_mass; M[i0 + numX + 2] += 0.25f * quad_mass;
    }
```

An interior particle so carries the mass of one quad (8 g on the 20×20 grid), a particle on an edge half of that and a corner a quarter. Giving every particle the same mass would make the edges twice and the corners four times too heavy. The masses add up to exactly the weight of the cloth, so changing the grid resolution keeps the same cloth weight.

In the position based dynamics demos the inverse masses are `W[i] = 1 / M[i]`, so light edge particles move more when a constraint is corrected. The GPU demos pass the mass of an interior particle to the shader and the kernels, which halve it for particles on an edge (twice at a corner) from the particle's grid position, so no per-particle mass buffer is needed.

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

Kd is stored as a negative number because it multiplies the rate of stretching directly. A useful measure is the damping ratio of one spring, `|Kd| / (2·sqrt(Ks·m))`: with Ks = 500 and m = 0.008 kg the critical value is |Kd| ≈ 4, so Kd = -0.25 is lightly damped and Kd = -2 is about half critical.

## Fixed time step

Every demo advances the simulation in fixed steps of 1/60 s, independent of the frame rate. Each frame adds the real elapsed time to an accumulator and takes as many fixed steps as fit. The core's `opencloth::FixedTimeStep` (`opencloth/stepping.h`) does the bookkeeping:

```cpp
opencloth::FixedTimeStep stepper(timeStep, 5);   // 1/60 s steps, at most 5 after a slow frame

// every frame
stepper.AddTime(frameTimeQP / 1000.0);           // milliseconds -> seconds
while (stepper.TakeStep())
    StepPhysics(stepper.step);
```

Inside, `AddTime` adds to the accumulator and caps it at 5 steps, and `TakeStep` takes one step off while a whole step fits.

The cap stops a long pause (a breakpoint, dragging the window) from triggering hundreds of steps at once.

## Substeps

Explicit integrators are only conditionally stable: the step h must be small compared with the period of the stiffest spring, roughly `h < 2 / ω` with `ω = sqrt(k_eff / m)`. With real stiffness values and particles of a few grams, a 1/60 s step is far too large. The lumped masses make the edge and corner particles even lighter (a quarter of the mass at a corner), and they set the limit. `StepPhysics` therefore splits each step into `SUBSTEPS` smaller ones:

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
| Explicit Euler (and the textured and wind variants) | 48 |
| Semi-implicit Euler (see [[Semi-Implicit Euler]]) | 24 |
| Verlet | 24 |
| Verlet on the GPU (GLSL, CUDA, OpenCL and their CPU modes, 64×64 grid) | 48 |
| IMEX | 8 (it is stable with fewer, but smaller steps give a smoother drape) |
| Meshless FEM | 10 |
| Implicit Euler | none: unconditionally stable |
| Position based dynamics | none: positions are projected onto the constraints |

Raising Ks, lowering the particle mass or making the grid finer shortens the stiffest period, so those changes may need more substeps. A symptom of too few substeps is jitter that never settles or a cloth that explodes within a second. The values above leave a margin: for example the GPU cloth blows up below about 30 substeps, and explicit Euler blows up at 24 when a corner is pulled hard.

The GPU demos use the same spring stiffness as the CPU demos, which for a square grid describes the same fabric at any resolution. Their particles are much lighter (0.8 g, 0.2 g at a corner), so their spring damping is lower (Kd = -0.05), since strong explicit damping on so little mass would need even smaller steps.

_Last modified: 17 December 2026_
