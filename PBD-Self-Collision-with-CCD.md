`OpenCloth_PBD_SelfCollision_CCD` stops the cloth from passing through itself by testing the **moving triangles and edges**, not just keeping particles apart. This is continuous collision detection (CCD). Unlike the [[particle-based version|PBD Self-Collision]], it cannot end up tangled: as long as the cloth starts without intersections, no motion, not even a violent drag, can pull it through itself.

**Keys:** **1** hanging cloth (**R** releases the two pinned corners), **2** ribbon around a cylinder, **3** cloth on a rotating sphere, **4** falling ribbon, **C** toggles self-collision, **D** cycles the broad-phase debug view, **W** wireframe, **Space** resets the scene. The window title shows the number of contacts and of particles frozen by the fail-safe, and the time spent in the broad and narrow phase.

For a line-by-line explanation of the code, with links into the source, see [[CCD Code Walkthrough]].

## Scenes

Scenes 2 and 3 follow the classic examples of Bridson, Fedkiw and Anderson (2002).

* **1 – Hanging cloth:** the same 4 × 4 m sheet (30 × 30 quads) as in the particle-based demo, hanging above the ellipsoid. Release it and it drapes over the ellipsoid and piles up on the ground.
* **2 – Ribbon around a cylinder:** a light cylinder (0.05 kg, 0.2 m radius) hangs in a loop of a 0.2 × 3.9 m ribbon (4 × 78 quads), whose two upper end rows are held still, close together. The cylinder turns about the vertical axis, 2.5 turns in 10 s, carrying the loop around, so the two strands twist into a rope. Winding the strands around each other takes up ribbon length, so the rope tightens and lifts the cylinder; its weight keeps the ribbon taut. The cylinder only moves up and down; its turning is prescribed. A heavier cylinder stretches the ribbon instead, because position based constraints give way under a load hundreds of times the mass of the particles.
* **3 – Cloth on a rotating sphere:** a 3.2 × 3.2 m cloth (40 × 40 quads) drapes over a sphere of 0.5 m radius resting on the ground. After 2 s the sphere starts to spin about the vertical axis (2 rad/s). It grips the cloth by friction and drags it around, while the cloth lying on the ground holds back, so the cloth twists into folds around the sphere. This cloth is softer than in the other scenes (bending stiffness 0.02 instead of 0.5, `SPHERE_BEND`), so it wrinkles into many small spiral folds rather than a few broad lobes.
* **4 – Falling ribbon:** a 0.4 × 50 m strip (2 × 500 quads) with a loose wave, hanging from 52 m down to 2 m, in front of the ellipsoid. It falls and piles up in coils on the ground, which gives lots of self-contact.

In scene 2 the end rows are held still (zero inverse mass), so the constraints and collisions never move them.

### Colliders and friction

The cylinder and the sphere push particles out of their surface (plus 1 cm) after the constraints. The hanging cylinder is pushed back too: each contact is shared between the particle and the cylinder in proportion to their inverse masses, which is how the ribbon's tension lifts it. Both apply **Coulomb friction** in the position based form of Macklin et al. (2014), `FrictionCorrection`:

* `depth` is how far the contact pushed the particle out in this substep, which is proportional to the normal force;
* `slide` is how far the particle moved along the surface in this substep, relative to the surface;
* if `|slide| < μ·depth`, the particle sticks (static friction); otherwise it slides on, slowed down by `μ·depth` (kinetic friction).

For the turning cylinder and the spinning sphere, `slide` is measured relative to the moving surface, `ω × r · h`, which is what makes them drag the cloth. The coefficients are μ = 0.5 for the cylinder, μ = 5 for the sphere (rubbery: a draped cloth presses only lightly on it, and a smaller μ lets the sphere spin underneath), and μ = 0.8 for the ground in the sphere scene. Gripping the cloth completely on both the sphere and the ground stretched it up to five times its length, since nothing could slip; with Coulomb friction on the ground, the cloth there slips once the twist pulls hard enough.

The other scenes keep the ground friction of the other demos (half the sliding removed per substep) and the ellipsoid without friction.

## Why particles are not enough

The particle-based demo pushes particles apart along the line between them. It never asks which side of the cloth a particle is on, so once a layer has passed through another one, it holds the crossed state in place. To prevent crossings, we have to detect the moment a vertex passes through a triangle, or an edge through another edge, and stop it there.

## Continuous collision detection

Within a substep, every particle moves in a straight line from its start position `X` to its end position `tmp_X` (after the PBD solver):

```
x(t) = X + t (tmp_X - X),   t in [0, 1]
```

A vertex can pass through a triangle, or an edge through another edge, only at a moment when the four points involved are **coplanar**. For points a, b, c, d moving linearly,

```
f(t) = ((b - a) × (c - a)) · (d - a)
```

is a cubic in t. Its roots in [0, 1] are the candidate collision times. At each root we compute the closest points (point–triangle or segment–segment) and check whether the primitives really touch. This is the method of Bridson, Fedkiw and Anderson (2002). Two kinds of pairs are tested:

* **vertex–triangle**, for every vertex and every triangle it does not belong to
* **edge–edge**, for every pair of edges that do not share a vertex

A pair also counts as colliding if it **ends closer than the cloth thickness** (2 cm). That keeps layers a little apart, so CCD rarely has to deal with surfaces that already touch.

### Robustness details

* **Double precision.** The cubic is sensitive to rounding, so all CCD computations use doubles.
* **Quick rejection.** On [0, 1] a cubic lies inside the convex hull of its Bernstein coefficients `c0`, `c0 + c1/3`, `c0 + (2c1 + c2)/3`, `c0 + c1 + c2 + c3`. If all four have the same sign there is no root, and that rejects most pairs before any root finding.
* **Root finding.** The cubic is split at its extrema into monotonic pieces, and each piece with a sign change is bisected.
* **Nearly coplanar motion.** When particles lie almost flat in one plane (cloth resting on the ground) and barely move, the cubic is dominated by rounding and can miss a crossing. As a backup, a pair also collides if it changes sides between start and end while it is close and overlapping.

## Collision response

Every collision is stored in one common form: four particles `i[k]` with weights `w[k]`, such that the separation along the contact normal `n` is `dot(n, Σ w[k] x[i[k]])`.

| Pair | Weights |
|---|---|
| vertex p – triangle (a, b, c), closest point `u a + v b + s c` | `1, -u, -v, -s` |
| edge (p1, p2) – edge (q1, q2), closest points at parameters α, β | `-(1-α), -α, 1-β, β` |

`n` is oriented so that the separation was positive at the start of the substep. The response moves the end positions like a PBD constraint, in proportion to each particle's weight and inverse mass, until the pair is `thickness` apart again on the side it started on:

```cpp
delta = thickness - separation;
s = delta / Σ w[k]² W[k];
tmp_X[i[k]] += s * w[k] * W[k] * n;
```

Three limits keep this well behaved:

* No particle moves more than half a grid spacing per pass. Otherwise a particle with a tiny weight, paired with others that cannot move, would get a huge kick.
* A particle is never pushed into the ground. The ground collision of the next substep would push it back up, possibly through the layer above it.
* Up to 5 passes. After the first pass, only pairs that include a particle moved in the previous pass are tested again; the others have not changed.

## The fail-safe

Pushing pairs apart can create new collisions with their neighbours, and 5 passes are not always enough. Anything that still **crosses** after the passes is put back at its start position `X`, which is collision free. Freezing can in turn create crossings with moving neighbours, so this repeats until nothing crosses. It always ends: at worst every particle involved is back where it started.

This guarantees that the cloth never passes through itself. The price is that frozen particles lose their motion for that substep, so a very violent drag can make the cloth look briefly stuck.

## Broad phase

Testing all pairs of primitives every substep would be far too slow. Instead:

* Every particle gets a **box** it is expected to stay in until the end of the frame: its start and end positions, plus 1.5 × its speed × the remaining time (at most 3 grid spacings), plus the thickness and a small margin. Each triangle and edge box is the union of its particles' boxes.
* The boxes are entered into a **spatial hash**: cells of two grid spacings, sorted per table entry with a counting sort. Each vertex searches the cells of its box for triangles, and each edge searches for edges. Pairs whose boxes overlap become candidates.
* The candidates are found **once per frame** and reused in all 4 substeps and all passes. If a particle leaves its box, they are rebuilt.
* Particle speed is limited to one grid spacing per substep, which keeps the boxes small.
* **Substep box test.** The frame boxes are large while the cloth moves fast (40,000–130,000 candidates), and most candidate pairs are far apart within any one substep. So before the narrow phase, each pair is checked against the particles' boxes for the current substep only: start to end position, enlarged by the thickness. Every narrow-phase test needs the two primitives to come within the thickness during the substep, so a pair whose substep boxes are apart is skipped. This skips about 85% of the candidates and makes the demo 1.8–2.8× faster. Rebuilding the candidates every substep with tight boxes instead was tried, and was slower: the rebuild costs more than it saves.

### Debug view

Press **D** to cycle through views of the broad phase:

| View | Shows |
|---|---|
| hash grid cells | the cells of the triangle hash that hold at least one triangle box, blue (one triangle) to red (the most crowded cell) |
| particle boxes | every particle's box for the frame (yellow); fast particles get large boxes |
| candidate pairs | vertex to triangle centre (orange) and edge centre to edge centre (magenta) for pairs that went to the narrow phase; dark lines are pairs skipped by the substep box test |

The window title shows the broad-phase rebuilds and time, the candidates, the pairs tested in the narrow phase, and the narrow-phase time per frame.

### Why a hanging cloth still costs time

Even when the cloth hangs still, about 6,000 candidate pairs reach the narrow phase: triangles a grid spacing or two apart in the flat cloth. They are close, so no box test can skip them, yet a flat or gently curved region cannot collide with itself. Skipping them needs **self-collision culling**: normal cones (Provot 1997; Volino and Magnenat-Thalmann 1994) on a bounding volume hierarchy, which skip whole regions whose normals all point roughly the same way, or connectivity-based culling (Tang et al. 2008). See *Possible improvements*.

## Other details

* The dragged particle moves through `tmp_X` like any other particle, at most half a grid spacing per substep, so the collision handling sees its motion and can stop it at the cloth.
* 4 substeps per 1/60 s with 10 PBD iterations each, as in the particle-based demo.

## Results

Measured in a test program that runs the demo's simulation code on the CPU, with the scenes of the time (the falling ribbon was then 0.3 × 10 m). After every frame it checks every edge against every triangle for a proper crossing, in double precision:

| Run | Self-collision (CCD) on | Off |
|---|---|---|
| Hanging cloth, released, no dragging | 0 crossings | up to 49 |
| Hanging cloth, a corner dragged in loops at about 4, 8 and 11 m/s | 0 crossings | many |
| Falling ribbon, no dragging | 0 crossings | up to 148 |
| Falling ribbon, an end dragged in loops at about 4, 8 and 11 m/s | 0 crossings | many |

**Cost** on the test machine: about 16–20 ms per 1/60 s while the cloth falls and rests, and up to about 65 ms during the most violent drag, when the fail-safe freezes many particles and the candidates are rebuilt often. The particle-based demo needs about 6–8 ms, and the cloth without self-collision about 3 ms.

## Comparison with the particle-based demo

| | [[PBD Self-Collision]] | PBD Self-Collision with CCD |
|---|---|---|
| Tests | particle pairs | vertex–triangle and edge–edge, over the whole substep |
| Can tunnel or tangle | yes, under violent dragging | no |
| Layer spacing | one grid spacing (0.133 m) | 2 cm |
| Cost | lower | higher |
| Code | about 100 lines | about 550 lines |

## Possible improvements

* **Impact zones** (Provot 1997, Bridson et al. 2002): instead of freezing the particles involved in unresolved collisions, move each group rigidly. This keeps their motion and looks smoother under violent dragging.
* **Friction** between layers: limit the relative tangential motion at each contact, as the colliders already do.
* A **BVH with normal cones** for the broad phase. The cloth's topology never changes, so the hierarchy can be built once and refitted every step, which Teschner et al. (2004) report as about ten times faster than rebuilding. Its main advantage for self-collision is normal-cone culling, which skips flat regions entirely (see *Why a hanging cloth still costs time*). The spatial hash cannot do that, though PSCC (Tang et al. 2018) adds normal cones to spatial hashing on the GPU. The Roadmap (0.3) plans both, with a benchmark.

## On the core: `demos/self_collision`

Since 0.3 the CCD of this demo is in the core library (`core/include/opencloth/ccd.h`, with a BVH or spatial hash broad phase), and `demos/self_collision` runs it in ten scenes, also in the browser ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html)). Besides the resolve passes and the fail-safe above, the pairs closer than twice the thickness are gathered once a substep and kept apart inside PBD's iterations, with Coulomb friction between the layers, so that stacks of cloth settle. All the scenes are in the [[Gallery]]; the whole pipeline, as it is now, is on the [[Collision]] page.

| | | |
|:---:|:---:|:---:|
| ![A falling ribbon coiled into a pile](images/self-collision-ribbon-pile.jpg) | ![Ten sheets stacked over a sphere](images/self-collision-ten-sheets.jpg) | ![A cylinder winding up a ribbon sling](images/self-collision-sling.jpg) |
| Falling ribbon | Ten sheets | Cylinder winding up a sling |

## References

* R. Bridson, R. Fedkiw and J. Anderson, *Robust Treatment of Collisions, Contact and Friction for Cloth Animation*, SIGGRAPH 2002
* X. Provot, *Collision and self-collision handling in cloth model dedicated to design garments*, Graphics Interface 1997
* C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann 2004 (closest point routines)
* M. Teschner et al., *Optimized Spatial Hashing for Collision Detection of Deformable Objects*, VMV 2003

_Last modified: 16 December 2026_
