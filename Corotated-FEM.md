Corotated linear finite elements simulate a body as an elastic solid rather than a network of springs. Each element (a tetrahedron of a soft body, or a triangle of a cloth) has the stiffness of linear elasticity, from Young's modulus and Poisson's ratio. Its rotation is taken out before the elastic force is computed, so the body can turn and swing freely while it resists only real deformation.

It is the 0.1 demo `OpenCloth_CoRotated_Linear_FEM` (after Erleben et al., *Physics-Based Animation*, chapter 10). Since 0.4 it is in the core as `opencloth::CorotatedFem` (`core/include/opencloth/corotated_fem.h`, #57), in `demos/corotated_fem`, and in both [[OpenCloth App]]s as "Corotated FEM". The same code also handles cloth: its triangles become membranes, as in Etzmuss, Keckeisen and Strasser (2003).

![Corotated FEM in the app: the soft body (a foam beam of 450 tetrahedra) and the cloth (800 triangle membranes)](images/corotated-fem.jpg)

## Linear elasticity

Inside an element the displacement is linear, so each corner i has a constant shape-function gradient bᵢ. For a tetrahedron these are the rows of Dm⁻¹, Dm being its rest edges; b₀ is minus their sum. Linear elasticity then gives a constant stiffness, one 3×3 block for each pair of corners:

$$
K_{ij} = A \left( \lambda \mathbf{b}_i \mathbf{b}_j^\top + \mu \mathbf{b}_j \mathbf{b}_i^\top + \mu (\mathbf{b}_i \cdot \mathbf{b}_j) \mathbf{I} \right)
$$

$A$ is the rest volume, and $\mu = \frac{E}{2(1 + \nu)}, \qquad \lambda = \frac{E \nu}{(1 + \nu)(1 - 2\nu)}$ are the Lamé parameters. The elastic force is $f = -K (x - x_{rest})$. This is the same matrix as Erleben's Ke, written for any dimension.

## Why rotations break it, and how corotation fixes it

The term $K (x - x_{rest})$ is only right for small displacements. Turn an element rigidly and $x - x_{rest}$ is large, so linear elasticity sees a deformation and pushes back. A cantilever that sags then swells, and a cloth that turns balloons. In `test_corotated_fem`, moving the 0.1 demo's beam rigidly (turned 92° and shifted) costs up to $1.5 \times 10^5$ N of force per particle under plain linear elasticity.

Corotation (Müller et al. 2002, "stiffness warping") measures each element's rotation R and computes the force in the element's own rest frame:

$$
\begin{aligned}
\mathbf{f}_i &= -\mathbf{R} \sum_j \mathbf{K}_{ij} (\mathbf{R}^\top \mathbf{x}_j - \mathbf{x}_{\text{rest}, j}) \cr
&= -\sum_j \mathbf{K}'_{ij} \mathbf{x}_j - \mathbf{f}_{0i}, \qquad \mathbf{K}'_{ij} = \mathbf{R} \mathbf{K}_{ij} \mathbf{R}^\top, \qquad \mathbf{f}_{0i} = -\mathbf{R} \sum_j \mathbf{K}_{ij} \mathbf{x}_{\text{rest}, j}
\end{aligned}
$$

A rigid motion now costs nothing: the same test gives 2·10⁻⁹ N, which is rounding.

**The rotation.** $R$ is the rotation in the polar decomposition $F = R·S$ of the deformation gradient $\mathbf{F} = \mathbf{D}_s \mathbf{D}_m^{-1}$ (`PolarRotation` in `opencloth/energy.h`). The core takes the eigenvectors $V$ of $F^\top F$, then sets R = U \cdot V^\top with U's columns \frac{\mathbf{F} \mathbf{v}_i}{\sigma_i}. For an inverted element $(\det \mathbf{F} < 0) it flips the direction of the smallest singular value, as Irving et al. (2004) do, so $R$ stays a proper rotation and the element is pushed back out instead of kept inside out. A flat element also gets a rotation. The 0.1 demo used Erleben's cheaper estimate instead: it built a matrix from the rest edges and the current edges' cofactors, then made it orthonormal by Gram–Schmidt. For small strains the two agree.

## Triangles: cloth as membranes

A triangle's rest frame is its own plane, with one axis along its first edge. There Dm is 2×2, the bᵢ are 2D, and $K_{ij}$ is 2×2 with the plane-stress $\lambda = \frac{E \nu}{1 - \nu^2}$, E being Young's modulus times the thickness, in N/m. $R$ is the 3×2 rotation of the triangle's 3×2 $F$ (also in `PolarRotation`). So $K'_{ij} = R K_{ij} R^\top$ is stiff only within the current plane of the triangle, and the cloth bends freely. That is Etzmuss et al.'s corotational membrane. Bending comes from springs between the ends of the cloth's bending triples, the same springs the mass-spring methods use, entered into the matrix through their clamped Hessians (see [[Core Library]], *Energies and constraints*).

## One step

$K'$ is held fixed for the step, and implicit Euler is linearised as in the 0.1 demo:

$$
\begin{aligned}
\big(\mathbf{M}(1 + h\alpha) + (h\beta + h^2)\mathbf{K}' - h\mathbf{D} - h^2\mathbf{J}\big) \mathbf{v}_{\text{new}} &= \mathbf{M}\mathbf{v} + h(\mathbf{f}_{\text{ext}} - \mathbf{K}'\mathbf{x} - \mathbf{f}_0 + \mathbf{f}_{\text{bend}} + \mathbf{f}_{\text{plastic}}) - h\mathbf{D}\mathbf{v} \cr
\mathbf{x}_{\text{new}} &= \mathbf{x} + h\mathbf{v}_{\text{new}}
\end{aligned}
$$

Here $\alpha$ is the mass damping $(\frac{1}{s})$, $\beta$ the stiffness damping ($s$), and $J$ and $D$ the Jacobians of the bending springs and the mouse spring. The matrix is stored as 3×3 blocks in a fixed sparsity pattern, built once from the elements, and solved with conjugate gradients preconditioned by the inverses of the diagonal blocks. Fixed particles do not move.

**Plasticity** (tetrahedra, as the 0.1 demo, after O'Brien et al. 2002 and Müller and Gross 2004). When the elastic part of an element's strain exceeds *yield*, it creeps into a plastic strain at the rate *creep*, and the plastic strain is limited to *max plastic*. The element then rests in that deformed shape. Bend the beam hard and it stays bent.

## Against the 0.1 demo

`test_corotated_fem` runs the demo's block for one second with the same parameters: 10 × 3 × 3 cubes of 10 cm, E = 5 MPa, ν = 0.33, 1000 kg/m³, plastic, held at x = 0. The positions are compared with ones recorded from the demo itself. They agree to 4 mm, with a tip sag of 2.8 cm. The difference is not the rotation: with the demo's Gram–Schmidt rotation the core still differs by as much. It comes from the solver. The demo stopped its conjugate gradients after 20 iterations, before they converged, and a solve that stops early damps the motion. With the demo's stopping rule the core comes within 0.9 mm. The core solves to its tolerance (relative residual $10^{⁻³}$), so its beam swings a little further.

After settling, the beam sags 2.8 cm. An Euler–Bernoulli cantilever would sag $\frac{w L^4}{8 E I} = 3.3$ cm: linear tetrahedra are a little too stiff in bending, as is well known.

## In the app

* **Body**: the soft body is the scene's beam, a light foam: E = 30 kPa, ν = 0.33, 15 kg/m³, one step a frame. The cloth is 1000 N/m with ν = 0.3, bending springs of 600 N/m and 4 substeps a frame. With one, the falling cloth lands deep in the ellipsoid, and the contact's push puts energy in, since nothing like strain limiting takes it up.
* **Stiffness warping**: switch it off to see plain linear elasticity.
* **Plasticity** (soft body): yield, creep and the largest plastic strain.
* Young's modulus, Poisson's ratio and the bending springs rebuild K. Damping and the solver's settings apply at once.

The GPU version, after Rodriguez-Navarro and Susin (VRIPHYS 2006), is planned for 0.6 (#52).

## Seeing the elements

**Display > Elements** in both apps, shown when Corotated FEM is the method, is a debug view of the finite elements. `CorotatedFem::ElementStates` gives the following for each element:

* its rotation $R$;
* the size of its corotated strain, $\lambda \,\mathrm{tr}(\varepsilon) I + 2\mu \varepsilon$;
* the von Mises stress of its linear stress $\lambda \,\mathrm{tr}(\boldsymbol{\varepsilon})\mathbf{I} + 2\mu\boldsymbol{\varepsilon}$ (plane stress for the membranes);
* its plastic strain;
* its volume (area) over its rest volume;
* the angle it has turned from its rest orientation.

The view can show these in three ways:

* **Colour by** strain, stress, volume change, plastic strain or rotation. The colours are viridis, from dark blue to yellow, over the 2nd to 98th percentile or a range you set, with a colour bar. A tetrahedron turned inside out is drawn magenta.
* **Shrink** draws each element on its own, shrunk towards its centre, so the tetrahedra inside the beam show.
* **Rotation frames** draws each element's R at its centre: x red, y green, z blue (a triangle's normal is blue).

![The beam coloured by von Mises stress, shrunk, with rotation frames; the cloth's triangles coloured the same way](images/fem-elements.jpg)

The beam's stress is largest at its held end, along its top and bottom, as a cantilever's should be. The cloth's is largest at the two pinned corners. The colours always show the corotated strain and stress, with each element's rotation taken out, even when stiffness warping is off. Colour by **rotation** to see how far the elements have turned: that is the part plain linear elasticity mistakes for deformation.

## In the code

* `core/include/opencloth/corotated_fem.h`: `CorotatedFem` (`InitTets`, `InitTriangles`, `Step`, `ElasticForces`, `ElasticEnergy`, `ElementStates`)
* `core/include/opencloth/energy.h`: `PolarRotation`, the Lamé parameters, the bending springs' Hessians
* `demos/corotated_fem/main.cpp`: the demo's beam (key 1) and the cloth (key 2); Space toggles stiffness warping, P plasticity
* `app/methods/corotated_fem_method.cpp`, `web/app/core.js` (`CorotatedFem`), `web/app/methods.js`
* `core/tests/test_corotated_fem.cpp`

On the GPU, the cloth's membranes and the soft body's tetrahedra on GPU Implicit Euler's solver: [[Corotated FEM on the GPU]].

## References

1. K. Erleben, J. Sporring, K. Henriksen and H. Dohlmann, *Physics-Based Animation*, Charles River Media, 2005, chapter 10.
2. M. Müller, J. Dorsey, L. McMillan, R. Jagnow and B. Cutler, "Stable Real-Time Deformations", Symposium on Computer Animation 2002, pp. 49–54.
3. M. Müller and M. Gross, "Interactive Virtual Materials", Graphics Interface 2004, pp. 239–246.
4. O. Etzmuss, M. Keckeisen and W. Strasser, "A Fast Finite Element Solution for Cloth Modelling", Pacific Graphics 2003, pp. 244–251.
5. G. Irving, J. Teran and R. Fedkiw, "Invertible Finite Elements for Robust Simulation of Large Deformation", Symposium on Computer Animation 2004, pp. 131–140.
6. J. F. O'Brien, A. W. Bargteil and J. K. Hodgins, "Graphical Modeling and Animation of Ductile Fracture", SIGGRAPH 2002, pp. 291–294.
7. D. Baraff and A. Witkin, "Large Steps in Cloth Simulation", SIGGRAPH 1998, pp. 43–54.

_Last modified: 26 December 2026_
