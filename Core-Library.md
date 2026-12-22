`core/` holds `opencloth_core`, the code the OpenCloth demos share. It has no OpenGL and needs nothing but a C++14 compiler, so it builds and runs its tests anywhere, also on a machine without a screen. Every method of the 0.1 demos is in it (since 0.4), with the collision pipeline (0.3); the methods planned in the [[Roadmap]] (XPBD, Vertex Block Descent, Projective Dynamics) will be written in it too, so that they can be compared on the same footing.

The full reference is [`core/README.md`](https://github.com/mmmovania/opencloth/blob/master/core/README.md). This page gives the overview.

## What is in it

| Header | Contents |
|---|---|
| `opencloth/cloth.h` | `ParticleData`: positions, velocities, masses and inverse masses as a structure of arrays (one array per component). `Cloth`: the particles with edges (structural and shear), triangles, bending triples and pinned particles. `MakeGrid()` builds the rectangular cloth of the demos. |
| `opencloth/mass_spring.h` | The mass-spring cloth: springs, forces (gravity, air drag, damped springs, the mouse spring), explicit Euler with the midpoint and RK4 options, semi-implicit Euler, Verlet, implicit Euler (Baraff and Witkin, conjugate gradients) and Provot's strain limiting. See [[Explicit Euler]], [[Semi-Implicit Euler]], [[Implicit Euler]] and [[Strain Limiting]]. |
| `opencloth/imex.h`, `banded_cholesky.h` | Implicit-explicit integration (Desbrun et al. 1999) with its filter factored once by a banded Cholesky factorization. See [[IMEX Integration]]. |
| `opencloth/tet_mesh.h` | Volumetric (soft) bodies (since 0.4): a `Cloth` with tetrahedra (`Cloth::tets`), its surface in `triangles` (facing out) and the tetrahedra's edges in `edges`, so collision, picking, drawing, springs and constraints work on it as on a cloth. `MakeTetBlock()` builds a box of cubes, five tetrahedra each, in the order of the 0.1 corotated FEM demo. |
| `opencloth/corotated_fem.h` | Corotated linear finite elements for tetrahedra and triangles, implicit Euler with conjugate gradients (since 0.4). See [[Corotated FEM]]. |
| `opencloth/meshless_fem.h` | Meshless finite elements (Müller et al. 2004): phyxels, their nearest neighbours, moving least squares deformation gradients, leapfrog steps (since 0.4). See [[Meshless FEM]]. |
| `opencloth/wind.h` | The wind (since 0.4): a pressure drag and skin friction on every triangle from the air's relative velocity, and gusts; every solver takes the forces. See [[Wind]]. |
| `opencloth/energy.h` | The elastic energies shared by the solvers (since 0.4): springs, triangle bending, StVK triangles and tetrahedra, each with gradient, Hessian (and one vertex's own block, for VBD) and a constraint form. See *Energies and constraints* below. |
| `opencloth/xpbd.h` | XPBD (since 0.45): the springs as constraints with compliance 1/ks and Lagrange multipliers, optional triangle bending, the mouse as a limited zero-length spring. See [[XPBD]]. |
| `opencloth/sbd.h` | Strain based dynamics (since 0.45): PBD on each triangle's or tetrahedron's strain tensor, a stiffness per stretch, shear and the area or volume. See [[Strain Based Dynamics]]. |
| `opencloth/vbd.h` | Vertex block descent (since 0.45): implicit Euler's step as the minimum of the incremental potential, a Newton step per particle on its 3 × 3 block, greedy colouring, Chebyshev acceleration, contacts as penalty energies with friction; on springs or StVK triangles and tetrahedra. See [[Vertex Block Descent]]; with `augmented`, AVBD (hard springs, ramped stiffness, hard contacts with a friction cone), see [[Augmented Vertex Block Descent]]. |
| `opencloth/pd.h` | Projective dynamics (since 0.45): local projections (springs to their rest length, triangles and tetrahedra to their nearest rotation) and a global solve with one matrix, factored once by the banded Cholesky factorization; Chebyshev acceleration. See [[Projective Dynamics]]. |
| `opencloth/fast_projection.h` | Inextensible cloth by fast projection (since 0.45, Goldenthal et al. 2007): the structural edges as constraints, Newton steps of one banded Cholesky solve until every edge is within the permissible strain, with halving and a line search; shear and bending springs implicit or explicit. See [[Efficient Simulation of Inextensible Cloth]]. |
| `opencloth/pbd.h` | Position based dynamics: distance and triangle bending constraints, velocity and centre-of-mass damping, the mouse constraint. |
| `opencloth/jacobi_verlet.h` | Jakobsen's position-based Verlet as fragment shaders compute it (Jacobi passes over the grid neighbours), after Simon Green, "Stupid OpenGL Shader Tricks" (GDC 2003): the CPU version of the GPU method, see [[Position-Based Cloth on the GPU]]. |
| `opencloth/interaction.h` | Picking the particle nearest to a point, the mouse spring, the PBD mouse constraint, dragging at a limited speed. |
| `opencloth/colliders.h` | The ground (with friction) and the ellipsoid. |
| `opencloth/contact.h`, `proximity.h`, `broad_phase.h`, `ccd.h`, `mesh_collider.h` | Collision (0.3): one contact representation for every solver, the narrow phase, a refitted BVH and a spatial hash, continuous collision detection and the self-collision step, triangle-mesh and signed-distance-field colliders. See [[Collision]]. |
| `opencloth/collision_pass.h` | One collision pass for any integrator (0.5): the obstacles with friction, self-collision with friction between layers, CCD with rigid impact zones; predictive contacts for PBD, XPBD and SBD, velocity-level self-collision for the force-based methods, untangling. See [[Collision]]. |
| `opencloth/contact_scenes.h` | The five contact benchmark scenes (0.5). See [[Contact Benchmarks]]. |
| `opencloth/ipc.h` | Incremental potential contact (0.5): a barrier on every contact, Newton's method and a line search that never lets the cloth pass through itself; lagged friction, obstacles, the thickness. See [[Incremental Potential Contact]]. |
| `opencloth/stepping.h` | Fixed time steps of 1/60 s, at most 5 after a slow frame. See [[Units and Time Stepping]]. |
| `opencloth/vec3.h` | `Vec3`, `Mat3` and `Mat4`, computed in the same order as GLM. |

## Precision

Every number in the core is an `opencloth::Real` (`opencloth/real.h`): `double` by default, `float` when `OPENCLOTH_FLOAT` is defined. Collision, the narrow phase and continuous collision detection in particular, needs double precision: the cubic solved for the time of impact is sensitive to rounding.

CMake builds both: `opencloth_core` in double (float with `-DOPENCLOTH_DOUBLE=OFF`) for the [[OpenCloth App]] and `demos/`, and `opencloth_core_float`, with which every test runs a second time. The 0.1 demos (until 0.4) used the float build; in it the solvers give their results to the last bit.

## The same results as the demos

The solvers were ported from the 0.1 demos with every operation in the same order, so in float they give the same numbers to the last bit. Two checks show it:

* `test_solvers_float` runs the demos' scene (the hanging cloth falling onto the ellipsoid) for one second with each solver and compares the positions with values recorded from the 0.1 demos. With GCC and Clang the difference is zero; the test allows 1 mm for compilers that round differently or fuse multiply-adds. In double (`test_solvers`) the demos' float rounding is gone; contact with the ellipsoid amplifies the difference to about 2 mm after a second, and the test allows 1 cm.
* During development, the core's solvers were put into the demos in place of their own code and the demos were run headless, mouse dragging included: every frame was identical.

## Energies and constraints

Every solver needs the same few energies, but in a different form. A force-based solver needs the gradient (the force is minus it), implicit Euler and Newton steps need the Hessian, Vertex Block Descent needs the 3×3 Hessian block of one particle, and position based solvers need a constraint C(x) and its gradient. `opencloth/energy.h` (#55) writes each energy once with all of these, so a material added there works with every solver, and comparing two solvers compares the solvers rather than two versions of the same spring.

**Distance energies.** A spring and PBD's triangle bending (Kelager et al. [4]) are the same energy on different combinations of points:

```
E = k/2 (|u| - rest)²,   u = Σ αᵢ xᵢ
spring            u = x_a - x_b                    α = (1, -1)
triangle bending  u = x_c - (x_a + x_b + x_c)/3    α = (-1/3, -1/3, 2/3)
```

With n = u/|u| and C = |u| - rest, the gradient is dE/dxᵢ = αᵢ·k·C·n and the Hessian blocks are αᵢ·αⱼ·K with

```
K = k (n nᵀ + (1 - rest/|u|) (I - n nᵀ))
```

K is the stiffness matrix of implicit cloth (Baraff and Witkin [1]; for springs, Choi and Ko [2]). When the spring is compressed (|u| < rest) the second term is negative, so K is not positive definite. The *clamped* Hessian drops that term, as Choi and Ko do and as implicit Euler always has, so that its matrix stays positive definite. The constraint form is C itself, the distance constraint of PBD (Müller et al. [3]), with gradient αᵢ·n and compliance 1/k.

**Elements.** A triangle (a membrane) or a tetrahedron (a volume) stores its rest shape as Dm⁻¹, the inverse of its rest edge vectors in its own frame, and its rest area or volume A. The deformation gradient F = Ds·Dm⁻¹ maps the rest shape to the current one, and a material is an energy density Ψ(F), so E = A·Ψ(F). This is the discretization of Sifakis and Barbič [5]. The first material is St. Venant-Kirchhoff ([5], [6]), with the Green strain G = (FᵀF - I)/2:

```
Ψ = μ G:G + λ/2 tr(G)²,    P = ∂Ψ/∂F = F (2μ G + λ tr(G) I)
```

The gradient for vertices 1, 2 (3) is the columns of A·P·Dm⁻ᵀ, and for vertex 0 minus their sum ([5], section 4.2, where the forces are minus this). The Hessian is exact: for each vertex and axis, the change of F gives the change of P and so the change of the gradient (the force differentials of [5]). A triangle is measured in its own plane, as the StVK cloth membranes of Volino et al. [7]. `LameFromYoung` and `MembraneLameFromYoung` turn Young's modulus and Poisson's ratio into μ = E/(2(1 + ν)) and λ = E·ν/((1 + ν)(1 - 2ν)) [6]. For a membrane (plane stress, Timoshenko and Goodier [8]), λ becomes 2μλ/(λ + 2μ) = E·ν/(1 - ν²), and Young's modulus is per unit width (times the thickness), in N/m. Corotated linear elements come with the FEM ports (#57), Neo-Hookean in 0.7.

**Any energy as a constraint.** `EnergyConstraint` turns an energy into a constraint C = √(2E) with gradient (dE/dx)/C, so that ½C² = E. XPBD writes an energy as U = ½·Cᵀ·α⁻¹·C with compliance α (Macklin et al. [9]), so any E ≥ 0 is the constraint √(2E) with α = 1. Servin et al. [10] wrote continuum elasticity as constraints in the same way.

**What the layer replaces.** Implicit Euler's spring Jacobians are now minus the clamped spring Hessian, and PBD's distance constraint takes its C and n from the layer. Both give the same results as before to the last bit. Damping is not an energy, so each solver keeps its own (spring damping, air drag, PBD's velocity damping).

**Tests.** `test_energy`, in both precisions, checks every gradient and Hessian against central differences: in double they agree to 10⁻⁹ or better. It also checks that each Hessian is symmetric, that the energy and gradient are zero at rest, and that a rigid rotation changes neither. Closed forms are checked too: a triangle stretched along an edge, and a uniformly scaled tetrahedron.

**References** (also listed in `energy.h`):

1. D. Baraff and A. Witkin, "Large Steps in Cloth Simulation", SIGGRAPH 1998, pp. 43–54.
2. K.-J. Choi and H.-S. Ko, "Stable but Responsive Cloth", ACM Transactions on Graphics 21(3) (SIGGRAPH 2002), pp. 604–611.
3. M. Müller, B. Heidelberger, M. Hennix and J. Ratcliff, "Position Based Dynamics", Journal of Visual Communication and Image Representation 18(2), 2007, pp. 109–118.
4. M. Kelager, S. Niebe and K. Erleben, "A Triangle Bending Constraint Model for Position-Based Dynamics", VRIPHYS 2010, pp. 31–37.
5. E. Sifakis and J. Barbič, "FEM Simulation of 3D Deformable Solids: A Practitioner's Guide to Theory, Discretization and Model Reduction", SIGGRAPH 2012 Course, part one ([course notes](http://www.femdefo.org/)).
6. J. Bonet and R. D. Wood, *Nonlinear Continuum Mechanics for Finite Element Analysis*, 2nd edition, Cambridge University Press, 2008.
7. P. Volino, N. Magnenat-Thalmann and F. Faure, "A Simple Approach to Nonlinear Tensile Stiffness for Accurate Cloth Simulation", ACM Transactions on Graphics 28(4), 2009, article 105.
8. S. Timoshenko and J. N. Goodier, *Theory of Elasticity*, 3rd edition, McGraw-Hill, 1970.
9. M. Macklin, M. Müller and N. Chentanez, "XPBD: Position-Based Simulation of Compliant Constrained Dynamics", Motion in Games (MIG) 2016.
10. M. Servin, C. Lacoursière and N. Melin, "Interactive Simulation of Elastic Deformable Materials", SIGRAD 2006, pp. 22–32.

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

In Visual Studio, `opencloth.sln` builds the core once as a static library (`visual_studio_project\opencloth_core.vcxproj`), which the app and `demos/` link.

_Last modified: 22 December 2026_
