Wind blows on the cloth through each of its triangles. Since 0.4 it is in the core as `opencloth/wind.h` (#59), in `demos/wind`, and in both [[OpenCloth App]]s as the **Wind** panel, for every CPU method and for the soft body as well as the cloth.

![The cloth in the wind (demos/wind): held at two corners, it catches the wind like a sail](images/wind.jpg)

## From the 0.1 demo to a force per triangle

The 0.1 demo `OpenCloth_ExplicitEuler_Wind` added the wind to gravity: the same acceleration for every particle, whichever way the cloth faced (see [[Adding Wind and Collision]]). A sheet edge-on to the wind was pushed as hard as one facing it.

The core gives each triangle a force from how it meets the air. Let w be the air's velocity, v the triangle's velocity (the mean of its corners'), A its area and n its unit normal. The relative velocity u = w - v splits into a part across the triangle, uₙ = (u · n) n, and a part along it, uₜ = u - uₙ. Then

```
f = ½ ρ_air A (Cₙ |uₙ| uₙ + Cₜ |uₜ| uₜ)
```

and a third of f goes to each corner. The first term is the pressure drag of a flat plate (Cₙ about 1). The second is a small skin friction along the surface (Cₜ = 0.02 by default). The force is the same from either side, so the triangles' winding does not matter. With still air (w = 0) the same formula is air drag. Fixed particles get no force, as with gravity. This is the per-triangle drag of Meyer, Debunne, Desbrun and Barr (2001) and of the triangle model in Keckeisen et al. (2004), with the flat plate's quadratic law.

For scale: the app's cloth is 4 × 4 m of 200 g/m², and weighs 3.2 kg (31 N). Face-on to a 3 m/s wind, ½ · 1.2 · 1 · 16 · 3² = 86 N, almost three times its weight. So a light cloth held at two corners flies like a flag in a gentle breeze.

## Gusts

The air's velocity is the mean wind plus an offset that follows an Ornstein–Uhlenbeck process: a random walk pulled back to zero. Each step of dt it becomes

```
o = o · e^(-dt/T) + s · √(1 - e^(-2dt/T)) · ξ
```

T is the gust time, s the gust strength (m/s rms), and ξ a normal random number (half of it vertically). The spread of o then settles at s, and a gust lasts about T. `Gusts` draws its random numbers from a seeded xorshift generator, so a run repeats exactly. The web app's port draws the same numbers. The 0.1 demo let the wind wander in a plain random walk, which drifts without bound.

## Every solver takes it

`ComputeWindForces()` fills one force per particle. Each solver takes it where it takes its other forces:

* **The mass-spring methods** (explicit Euler, midpoint, RK4, semi-implicit Euler, Verlet): `ForceParams::external`, added in `ComputeForces()` next to gravity. Midpoint and RK4 compute the wind again at each stage. Verlet passes its velocities x - x_last.
* **Implicit Euler and IMEX**: the same forces go into their f. The wind is treated explicitly; it does not enter the matrix.
* **PBD**: `PbdSolver::Predict(p, h, external)` adds h f/m to the velocities, as it adds gravity.
* **Corotated FEM and meshless FEM**: an `external` argument to `Step()`.

Without wind every solver computes exactly what it did before, so the comparisons with the 0.1 demos stay bit-exact. The GPU methods have no wind yet.

## Checks

`test_wind` (and `web/app/test_collision.mjs` for the web app) checks the following:

* There is no force in still air on a still cloth, nor when the cloth moves with the air.
* A unit square face-on to the air feels ½ ρ Cₙ A u², and edge-on only ½ ρ Cₜ A u². Each corner gets its share, the same with the winding flipped, and fixed corners none.
* A sheet of 1 m² and 0.2 kg falling flat in still air reaches its terminal speed √(2mg / (ρ Cₙ A)) = 1.81 m/s, to within 0.5 %.
* Gusts repeat from a seed. Over a long run their mean is the wind and their spread the strength asked for (half of it vertically), to within 5 %.
* Every solver blows a hanging cloth downwind and stays finite, and air rising under the meshless beam lifts it.

## In the app

The **Wind** panel is shared by the methods, and changing it does not restart them:

* **wind**: on or off;
* **speed** (3 m/s by default);
* **direction**: degrees about the vertical, 0 blowing along +z, off the held edge;
* **gusts** (1 m/s rms) and **gust time** (1 s);
* the drag coefficients **Cₙ** and **Cₜ**;
* an **arrow** above the held edge, showing the air's velocity.

`--wind S` in the C++ app and `?wind=S` in the web app start with the wind on at S m/s.

`demos/wind` is the 0.1 demo's scene with explicit Euler and this force. W turns the wind on or off, G the gusts, Left and Right turn it, and Up and Down change its speed.

## References

1. M. Meyer, G. Debunne, M. Desbrun and A. H. Barr, "Interactive Animation of Cloth-like Objects in Virtual Reality", *The Journal of Visualization and Computer Animation* 12(1), 2001, pp. 1–12.
2. M. Keckeisen, S. Kimmerle, B. Thomaszewski and M. Wacker, "Modelling Effects of Wind Fields in Cloth Animations", *Journal of WSCG* 12(1–3), 2004.

_Last modified: 17 December 2026_
