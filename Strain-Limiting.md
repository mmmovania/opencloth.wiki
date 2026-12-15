Mass-spring cloth with realistic stiffness still stretches visibly near the pinned corners, where every spring below them pulls on a few springs at the top. Making the springs stiffer would need ever smaller time steps. Instead, OpenCloth uses the strain limiting of Provot (*Deformation constraints in a mass-spring model to describe rigid cloth behavior*, Graphics Interface 1995): after each step, any spring longer than its allowed length is shortened directly by moving its end points.

## CPU version

For every spring longer than `maxLength = (1 + τ) · rest_length`, half of the excess is removed from each end. If one end is pinned, the free end takes the whole excess. The CPU-only demos allow τ = 0.1 (10 % stretch); the CPU modes of the two GPU Verlet demos use τ = 0, to match their GPU passes.


```cpp
glm::vec3 deltaP = X[p1] - X[p2];
float dist = glm::length(deltaP);
if (dist > maxLength) {
    glm::vec3 c = glm::normalize(deltaP) * (dist - maxLength) / 2.0f;
    if (p1 is pinned)      { X[p2] += 2.0f * c; V[p2] += 2.0f * c / dt; }
    else if (p2 is pinned) { X[p1] -= 2.0f * c; V[p1] -= 2.0f * c / dt; }
    else { X[p1] -= c; X[p2] += c; V[p1] -= c / dt; V[p2] += c / dt; }
}
```

The velocity update matters. The integrators that store velocity (explicit, semi-implicit and implicit Euler, IMEX) must change V by the same correction per unit time. Otherwise the next step moves the points straight back out and the cloth sags as if there were no limit.

**Verlet** stores no velocity. Its velocity is implied by `X - X_last`, so correcting X alone also corrects the velocity:

```cpp
if (p1 is pinned)      X[p2] += 2.0f * c;
else if (p2 is pinned) X[p1] -= 2.0f * c;
else { X[p1] -= c; X[p2] += c; }
```

## GPU version

On the GPU every particle is processed in parallel, so the springs cannot be visited one after another. Instead each particle looks at its structural and shear neighbours, sums the corrections it would get from every over-stretched spring, and applies the sum. This is a Jacobi iteration, compared with the Gauss-Seidel sweep of the CPU version:

```glsl
vec3 correction = vec3(0.0);
for each structural and shear neighbour p2:
    vec3 d = p2 - x_i;
    float len = length(d);
    if (len > rest_length) {
        float share = isPinned(neighbour) ? 1.0 : 0.5;
        correction += share * (len - rest_length) * d / len;
    }
x_i += relax * correction;
```

Two settings make the Jacobi version work:

* **Under-relaxation.** Adding the summed corrections at full strength overshoots: a particle with several stretched springs moves too far, and the cloth explodes within about a second. Scaling the sum by `relax = 0.5` is stable.
* **A few passes per substep.** Each pass only fixes part of the stretch, so the demos run `STRAIN_ITERATIONS = 2` passes after every Verlet pass.

On the 64×64 cloth, the worst stretch drops from about 2.4× to 1.15× the rest length with these settings, and the cloth settles cleanly. Averaging the corrections instead of summing them was also tried: it limits the stretch less and leaves the cloth jittering.

The same pass exists as a GLSL shader (`shaders/strain.fs`), a CUDA kernel (`strainLimit` in `verlet_kernel.cu`) and an OpenCL kernel (`strainLimit` in `verlet_kernel.cl`). Each one reads the positions written by the Verlet pass, writes corrected positions to the other buffer of the ping-pong pair, and passes the previous positions through unchanged.

_Last modified: 11 December 2026_
