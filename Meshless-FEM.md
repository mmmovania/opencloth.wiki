Meshless finite elements simulate an elastic solid without a mesh. The body is a cloud of points, called *phyxels* (physical elements). Each phyxel works out how it is deformed from the displacements of its nearest neighbours, by moving least squares, and from that its strain, its stress and the forces on it and on those neighbours.

It is the 0.1 demo `OpenCloth_MeshlessFEM`, after Müller, Keiser, Nealen, Pauly, Gross and Alexa, "Point Based Animation of Elastic, Plastic and Melting Objects" (SCA 2004), also written up in Gross and Pfister (eds.), *Point-Based Graphics*, chapter 7. Since 0.4 it is in the core as `opencloth::MeshlessFem` (`core/include/opencloth/meshless_fem.h`, #58), in `demos/meshless_fem`, and in both [[OpenCloth App]]s as "Meshless FEM".

![Meshless FEM: the 0.1 demo's block of 250 phyxels in demos/meshless_fem (left), and the app's beam coloured by stress, with each phyxel's rotation frame (right)](images/meshless-fem.jpg)

## Setting up the phyxels

Everything here is computed once, from the rest positions $X$. For each phyxel $i$, with $X_{ij} = X_j - X_i$ for each of its $k$ nearest neighbours $j (k = 10)$:

$$
\begin{aligned}
r_i &= \text{the mean distance to the neighbours}, \quad h_i = 3 r_i \quad \text{(the kernel's support)} \\
w_{ij} &= \frac{315}{64 \pi h_i^9} \left(h_i^2 - |x_{ij}|^2\right)^3 \quad \text{(the poly6 kernel)} \\
m_i &= s \cdot r_i^3 \cdot \rho, \quad s = \text{the mean over } i \text{ of } \frac{1}{\sum_j r_j^3 w_{ij}} \\
\rho_i &= \sum_j m_j w_{ij}, \quad V_i = \frac{m_i}{\rho_i} \\
A_i &= \sum_j x_{ij} x_{ij}^T w_{ij} \quad \text{(the moment matrix)} \\
d_j &= A_i^{-1} x_{ij} w_{ij}, \quad d_i = -\sum_j d_j
\end{aligned}
$$

The scaling factor $s$ is chosen so that the density estimate $\rho_i$ comes out near the material's density $\rho$. If the neighbours are nearly coplanar, $A_i$ is nearly singular. It is then regularised (a small multiple of its trace added to the diagonal), as section 3.3 of the paper suggests.

`NearestNeighbours()` finds the k nearest by brute force and takes neighbours at the same distance in the order of their indices. You can also give `Init()` neighbour lists of your own.

## A step

With the displacements $u = x - X$, moving least squares fits a linear displacement field around each phyxel. Its gradient gives the deformation gradient:

$$J_i = I + \sum_j (u_j - u_i) d_j^T$$

Then the strain, the stress and the forces:

$$
\begin{aligned}
\varepsilon &= J^T J - I \quad \text{(Green's strain, doubled, as the paper writes it)} \\
\sigma &= C \varepsilon \quad \text{(isotropic: Young's modulus } E\text{, Poisson's ratio } \nu\text{)} \\
F_e &= -2 V_i J_i \sigma_i \quad \text{(elastic)} \\
F_v &= -V_i k_v (\det J_i - 1) \text{cof}\, J_i \quad \text{(volume conservation)} \\
f_j &\mathrel{+}= (F_e + F_v) d_j, \quad f_i \mathrel{+}= (F_e + F_v) d_i
\end{aligned}
$$

$F_v$ is the gradient of $\frac{1}{2} V_i k_v (\det J_i - 1)^2$, so it pushes each phyxel's volume back towards its rest volume. Gravity, damping and the mouse spring are added, and the particles move by leapfrog (velocity Verlet): the positions with the forces at the start of the step, then the velocities with the mean of those forces and the forces at the new positions. Fixed phyxels do not move.

Leapfrog is explicit, so the step has to be short for the stiffness. The 0.1 demo takes 10 steps a frame.

## Against the 0.1 demo

The demo's block is 4 × 1 × 1 m, sampled by 10 × 5 × 5 phyxels, with E = 1.5 MPa, ν = 0.4, 1000 kg/m³, kᵥ = 100 and a damping force of 500 N s/m on every phyxel. It is held at x = 0. `test_meshless_fem` runs it for one second, 600 leapfrog steps, and compares the positions with ones recorded from the demo itself. The tip sags about half a metre.

**The neighbours decide the result.** On a lattice many neighbours are at the same distance, so "the ten nearest" is a choice. For example, phyxel 1, on an edge of the block, has several neighbours at the distance of its tenth nearest (diagonally across a cell, in different planes) and room for only some of them. The demo sorted the distances with `std::sort`, which leaves equal distances in no particular order, so its choice depends on the C++ library. The core breaks ties by index. On the demo's block the two choices differ for 101 of the 250 phyxels, and after one second the blocks are up to 5.4 cm apart.

So the demo's neighbour lists are recorded with its positions in `core/tests/reference_0_1.h`. Given those lists, the core comes within 4 µm of the demo, in double and in float, and so does the web app's JavaScript port.

**Two things the core does differently:**

* **The volume force.** The demo built the matrix in Fᵥ from the cross products of J's columns, but put them in its rows: it used the transpose of cof J. For a symmetric J (a pure stretch) the two are the same. For a turned phyxel they are not, and the force no longer turns with the body. The core uses cof J. In `test_meshless_fem`, a squeezed block is stepped from rest, and so is the same block turned by 69°. With cof J the moves agree once turned; with the transpose they differ by more than their own size. In the demo's scene, kᵥ is small next to E, and both versions stay within 4 µm of the demo.
* **The masses.** With ten neighbours the density estimate ρᵢ comes out near ρ, but the masses do not add up to the body's mass. The demo's block of 4 m³ at 1000 kg/m³ weighs 34 t instead of 4 t, and its phyxels' volumes add up to 36 m³. Weight and stiffness are both too large by the same factor, so the block sags as one of the right weight would, but it is far too heavy to push around with the mouse. `Init()` takes a `total_mass`: it scales the masses and the volumes together, so that the body weighs what it should and still sags the same. The test checks that the beam sags the same, to 1 cm, with and without the scaling.

## In the app

Meshless FEM simulates the scene's soft body, the foam beam of 10 × 3 × 3 cubes of 20 cm (see [[Corotated FEM]]). Its 176 particles are the phyxels; the tetrahedra are not used except to draw the surface. Meshless FEM is for solids only: a cloth's points lie in a plane, where the moving least squares fit cannot recover a 3D deformation (Aᵢ is singular). With the cloth scene selected it shows the soft body. The meshless method for cloth is [[Meshless Cloth]], whose shape functions live in the cloth's own 2D plane.

* **Material**: the same as Corotated FEM's beam (E = 30 kPa, ν = 0.33, 15 kg/m³), with the masses scaled to the beam's weight. With ten neighbours the phyxels are stiffer than the tetrahedra: the beam sags about 9 cm, where Corotated FEM's sags 30.
* **Substeps**: 16 a frame. Leapfrog is explicit: too few for the material and the beam blows up. **Auto substeps** (on by default) raises them to what the material needs, found again whenever Young's modulus, Poisson's ratio, the volume stiffness or the mass damping change. The step costs about half a millisecond in the C++ app at 16 substeps.
* **Damping**: mass damping (1/s) instead of the demo's 500 N s/m on every phyxel, which for the beam's light phyxels would itself need tiny steps.
* **Volume stiffness kᵥ**, Young's modulus and Poisson's ratio apply at once. **Neighbours** changes k and restarts.

## The stable step

An explicit step of h is stable while h ω ≤ 2 for the body's stiffest mode ω (and the damping is not too strong for h), the same limit as [[Semi-Implicit Euler]]'s. The mass-spring methods find ω from their springs; the phyxels have no explicit stiffness matrix, so `MeshlessFem::Rates()` finds the largest eigenvalue ω² of M⁻¹K by power iteration, 40 products K v, each from a forward difference of the elastic and volume forces, (f(x) − f(x + ε v)) / ε, with ε a millionth of the phyxel spacing. `SemiImplicitStableStep()` turns ω² and the damping rate into the stable step.

| Material | Stable from (substeps) | The apps take |
|---|---|---|
| E = 5 kPa, ν = 0.33 (the slider's lowest) | 4 | 6 |
| E = 30 kPa, ν = 0.33 (the default) | 10 | 14 (16 by default) |
| E = 100 kPa, ν = 0.33 | 17 | 25 |
| E = 1 MPa, ν = 0.33 | 54 | 77 |
| E = 30 kPa, ν = 0.49 | 35 | 51 |
| E = 1 MPa, ν = 0.49 | 202 | 290 |

Nearly incompressible material is the expensive case: as ν approaches 0.5 the stiffness against changes of volume grows without bound. The estimate is tight in both directions: `test_meshless_fem` (and the web app's tests) run the beam at the substeps it asks for, stable for 2 s, and at two thirds of them, where it blows up. The apps keep h within two thirds of the stable step, where the mass-spring methods keep 5 % inside theirs. The stable step is the free body's, but the contacts move phyxels within a step: a stiff beam whipping into the ellipsoid after a jump in Young's modulus blew up with a 5 % margin, and runs clean with 33 %.

**Young's modulus starts at 5 kPa.** Softer, the beam cannot hold its own weight: at 1 kPa its phyxels turn inside out (det J falls to −0.5). The Green strain has no force that turns an inverted phyxel back, so the body stays inverted, and a stiffer material afterwards blows up whatever the step. From 2 kPa the beam stays right side out; 5 kPa leaves a margin (det J above 0.93).

## Seeing the phyxels

**Display > Phyxels** in both apps, shown when Meshless FEM is the method, is a debug view. `MeshlessFem::PhyxelStates` gives the following for each phyxel:

* its deformation gradient J and its rotation (the polar decomposition of J);
* the size of its Green strain, $\frac{1}{2} |J^T J - I|$;
* the von Mises stress of σ;
* det J, its volume over its rest volume;
* the angle it has turned.

The view can show these in three ways:

* **Colour by** strain, stress, volume change or rotation. Each corner of the surface takes its phyxel's colour, in viridis from dark blue to yellow, over the 2nd to 98th percentile or a range you set, with a colour bar. A phyxel turned inside out (det J < 0) is magenta.
* **Neighbour links** draws each phyxel's lines to the neighbours its deformation is fitted to.
* **Rotation frames** draws each phyxel's rotation: x red, y green, z blue.

`demos/meshless_fem` shows the 0.1 demo's block. L shows the neighbour links, and J each phyxel's J as its three columns, as the 0.1 demo's Jacobian view did.

On the GPU, its neighbours in index textures: [[Meshless FEM on the GPU]].

## References

1. M. Müller, R. Keiser, A. Nealen, M. Pauly, M. Gross and M. Alexa, "Point Based Animation of Elastic, Plastic and Melting Objects", Symposium on Computer Animation 2004, pp. 141–151.
2. M. Gross and H. Pfister (eds.), *Point-Based Graphics*, Morgan Kaufmann 2007, chapter 7.
3. M. Müller, D. Charypar and M. Gross, "Particle-Based Fluid Simulation for Interactive Applications", Symposium on Computer Animation 2003 (the poly6 kernel).

_Last modified: 26 December 2026_
