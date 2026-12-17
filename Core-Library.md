`core/` holds `opencloth_core`, the code the OpenCloth demos share. It has no OpenGL and needs nothing but a C++14 compiler, so it builds and runs its tests anywhere, also on a machine without a screen. The 0.1 demos in `v0.1_demos/` keep their cloth in it; the collision pipeline (0.3) is in it, and the methods planned in the [[Roadmap]] (XPBD, Vertex Block Descent, Projective Dynamics and the 0.1 FEM methods) will be written in it, so that they can be compared on the same footing.

The full reference is [`core/README.md`](https://github.com/mmmovania/opencloth/blob/master/core/README.md). This page gives the overview.

## What is in it

| Header | Contents |
|---|---|
| `opencloth/cloth.h` | `ParticleData`: positions, velocities, masses and inverse masses as a structure of arrays (one array per component). `Cloth`: the particles with edges (structural and shear), triangles, bending triples and pinned particles. `MakeGrid()` builds the rectangular cloth of the demos. |
| `opencloth/mass_spring.h` | The mass-spring cloth: springs, forces (gravity, air drag, damped springs, the mouse spring), explicit Euler with the midpoint and RK4 options, Verlet, implicit Euler (Baraff and Witkin, conjugate gradients) and Provot's strain limiting. |
| `opencloth/pbd.h` | Position based dynamics: distance and triangle bending constraints, velocity and centre-of-mass damping, the mouse constraint. |
| `opencloth/jacobi_verlet.h` | Jakobsen's position-based Verlet as fragment shaders compute it (Jacobi passes over the grid neighbours), after Simon Green, "Stupid OpenGL Shader Tricks" (GDC 2003): the CPU version of the GPU method, see [[Position-Based Cloth on the GPU]]. |
| `opencloth/interaction.h` | Picking the particle nearest to a point, the mouse spring, the PBD mouse constraint, dragging at a limited speed. |
| `opencloth/colliders.h` | The ground (with friction) and the ellipsoid. |
| `opencloth/contact.h`, `proximity.h`, `broad_phase.h`, `ccd.h`, `mesh_collider.h` | Collision (0.3): one contact representation for every solver, the narrow phase, a refitted BVH and a spatial hash, continuous collision detection and the self-collision step, triangle-mesh and signed-distance-field colliders. See [[Collision]]. |
| `opencloth/stepping.h` | Fixed time steps of 1/60 s, at most 5 after a slow frame. See [[Units and Time Stepping]]. |
| `opencloth/vec3.h` | `Vec3`, `Mat3` and `Mat4`, computed in the same order as GLM. |

`v0.1_demos/common/cloth_glm.h`, outside the core, lets the 0.1 demos index the core's arrays as `glm::vec3`s (`X[i] += h * V.get(i)`), so their GLM code reads as before.

## Precision

Every number in the core is an `opencloth::Real` (`opencloth/real.h`): `double` by default, `float` when `OPENCLOTH_FLOAT` is defined. Collision, the narrow phase and continuous collision detection in particular, needs double precision: the cubic solved for the time of impact is sensitive to rounding.

CMake builds both: `opencloth_core` in double (float with `-DOPENCLOTH_DOUBLE=OFF`) for the [[OpenCloth App]] and `demos/`, and `opencloth_core_float` for the 0.1 demos, which read the core's arrays as `glm::vec3`s and copy them into float GPU buffers. In Visual Studio the 0.1 demos get `OPENCLOTH_FLOAT` from `visual_studio_project\opencloth_v0.1_common.props`. Every test runs in both precisions.

## The same results as the demos

The solvers were ported from the 0.1 demos with every operation in the same order, so in float they give the same numbers to the last bit. Two checks show it:

* `test_solvers_float` runs the demos' scene (the hanging cloth falling onto the ellipsoid) for one second with each solver and compares the positions with values recorded from the 0.1 demos. With GCC and Clang the difference is zero; the test allows 1 mm for compilers that round differently or fuse multiply-adds. In double (`test_solvers`) the demos' float rounding is gone; contact with the ellipsoid amplifies the difference to about 2 mm after a second, and the test allows 1 cm.
* During development, the core's solvers were put into the demos in place of their own code and the demos were run headless, mouse dragging included: every frame was identical.

## A step, put together

The explicit Euler demo's step, written with the core (48 substeps of `h`):

```cpp
#include "opencloth/cloth.h"
#include "opencloth/colliders.h"
#include "opencloth/mass_spring.h"
using namespace opencloth;

Cloth cloth = MakeGrid(grid);
cloth.Pin(0);
cloth.Pin(20);
ParticleData& p = cloth.particles;
std::vector<Spring> springs = MakeSprings(cloth, SpringStiffness());
ForceParams params;              // gravity -9.81 m/s^2
params.damping = -1.25f;         // air drag per kg
MouseDrag mouse;                 // index -1: no mouse
Ground ground;                   // y = 0
Ellipsoid ellipsoid;             // transform and inverse from the scene
Vec3Array f;

for (int s = 0; s < 48; s++) {
    ComputeForces(p, springs, params, mouse, f);
    IntegrateExplicitEuler(p, f, h);
    CollideGround(ground, p.x.data(), p.y.data(), p.z.data(), nullptr, nullptr, nullptr, p.size(),
                  [](size_t) {});
    CollideEllipsoid(ellipsoid, p.x.data(), p.y.data(), p.z.data(), p.size(),
                     [&](size_t i) { p.vx[i] = p.vy[i] = p.vz[i] = 0; });
    LimitStrain(p, springs, h);
}
```

The Verlet, implicit Euler and PBD steps are in `core/README.md` and `core/tests/test_solvers.cpp`. Each method also has a short program in [`demos/`](https://github.com/mmmovania/opencloth/tree/master/demos) that puts its step in a window with the mouse.

## Building and testing

CMake builds the core with the demos, and `ctest --test-dir build` runs its tests. It also builds on its own:

```
cmake -S core -B build-core
cmake --build build-core
ctest --test-dir build-core
```

In Visual Studio, `opencloth.sln` builds the core once as a static library (`visual_studio_project\opencloth_core.vcxproj`), which the app and `demos/` link; the 0.1 demos compile its sources through `opencloth_v0.1_common.props`.

_Last modified: 17 December 2026_
