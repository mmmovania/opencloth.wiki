`OpenCloth_PBD_SelfCollision` adds self-collision to the [[position based dynamics|Verlet and PBD]] cloth. Without it, a folding cloth passes straight through itself. This page explains the approach, how its parameters were chosen, and its main limitation.

Press **R** to release the sheet so it falls onto the ellipsoid and folds, **C** to toggle self-collision, **W** for wireframe and **Space** to reset. The window title shows the current number of contacts.

## The idea: keep particles apart

The simplest self-collision for a particle cloth treats every particle as a small sphere. **Every particle must stay at least `thickness` away from every particle that is not its near neighbour on the grid.** This is just another PBD constraint, an inequality distance constraint, so it slots into the solver loop next to the distance and bending constraints:

```cpp
glm::vec3 d = tmp_X[a] - tmp_X[b];
float len = glm::length(d);
if (len < thickness) {
    glm::vec3 corr = ((thickness - len) / (len * (W[a] + W[b]))) * d;
    tmp_X[a] += W[a] * corr;    // move apart, weighted by inverse mass
    tmp_X[b] -= W[b] * corr;
}
```

Because PBD derives the velocity from the corrected positions, the collision response needs no separate velocity handling.

### Choosing the thickness

The particles are points, so a particle could slip *between* the particles of another layer. A particle crossing a grid square is furthest from the particles at its corners when it passes the centre, `0.707 × spacing` away. The thickness must be larger than that.

The demo uses **one grid spacing** (4 m / 30 = 0.133 m). An earlier version used 0.75 spacings, which is just above 0.707. When the cloth was pulled hard, the constraints squeezed particles through that small margin, and the cloth tangled (see [Limitation](#limitation-tangling)). The cost of a larger thickness is that folded layers rest visibly apart, so the cloth looks a little thick. A finer grid allows a smaller thickness.

### Which pairs are excluded

Particles within **two grid steps** of each other are skipped. Their distances are already controlled by the distance and bending constraints, and testing them would only waste time.

## Finding close pairs: spatial hashing

Testing all pairs is O(n²): about 460,000 pairs for the 961 particles. The demo uses a spatial hash instead (Teschner et al., *Optimized Spatial Hashing for Collision Detection of Deformable Objects*, 2003):

1. Space is divided into cubic cells of size `1.5 × thickness`.
2. Each cell `(i, j, k)` is mapped to one of `2 × n` table entries by a hash function: `(i·92837111) ^ (j·689287499) ^ (k·283923481)`, modulo the table size.
3. The particles are sorted by table entry with a counting sort: count per entry, take a running sum, then fill in. Afterwards all particles of one entry are stored together.
4. For every particle, only the 27 cells around it are searched. Two different cells can map to the same entry, so a small "last seen" array makes sure every pair is reported once.

This runs **once per substep** on the predicted positions. It collects every pair closer than `1.5 × thickness`, and the solver then checks only those pairs in each of its iterations. The extra margin covers the small distances particles move during the iterations.

## Time stepping

* **4 substeps per 1/60 s, 10 solver iterations each.** A particle must not move further than the thickness in one substep, or it can jump over a layer without ever being close to it (tunnelling).
* The **damping** of the plain PBD demo is per frame; here it is spread over the substeps, so the cloth behaves the same.
* **Ground friction:** a particle touching the ground keeps only half of its sideways motion. Without friction the cloth slides out flat and never piles up into folds.

## Dragging

While a particle is dragged, its inverse mass is set to zero, so the solver moves its neighbours instead of pulling it back. The mouse moves a **drag target**, and the particle follows it by at most a quarter of the thickness per substep (about 8 m/s). If it jumped straight to the mouse, a fast drag would pull it, and the cloth behind it, through other layers.

## Results

Measured in a test program that runs the demo's simulation code on the CPU:

| Situation | Closest unconnected particles | Cloth passing through itself |
|---|---|---|
| Drop onto the ellipsoid, self-collision on | 0.133 m (the thickness) | no |
| Drop onto the ellipsoid, self-collision off | 0.03 m | yes |
| Dragging a point in loops through the draped cloth at 4, 8 and 11 m/s | 0.133 m once the drag ends | none remaining (a few briefly during the fastest drag) |
| The same drag with self-collision off | 0.007 m | over 300 edge–triangle crossings |

The simulation takes about 6–8 ms per 1/60 s on one core.

## Limitation: tangling

This method keeps particles apart, but it has **no notion of which side of the cloth a particle belongs on**. If two layers do pass through each other, for example after a violent drag that pulls a corner through the cloth, the constraint simply keeps the particles `thickness` apart on the wrong side. The cloth stays knotted: self-collision holds the crossed state in place instead of undoing it. Press **Space** to reset.

The limits above make this hard to trigger by normal dragging, but they cannot rule it out. Three ways of recovering were tried and none was reliable enough to keep:

* **Pausing self-collision for particles at a detected crossing**, so that the cloth can slide back through. This cleared the crossings in some cases, but it also turned drags that would otherwise have ended clean into tangles.
* **Pushing the crossing edge back through the triangle** it intersects. This was unreliable and made the cloth jitter.
* **A side-aware constraint** that remembers which side of the neighbour's surface a particle started on. This also made the cloth jitter.

Robust solutions need more machinery:

* **Prevent crossings completely** with continuous collision detection: test moving triangles against each other over the whole step (point–triangle and edge–edge tests), as in R. Bridson, R. Fedkiw and J. Anderson, *Robust Treatment of Collisions, Contact and Friction for Cloth Animation*, SIGGRAPH 2002. This is what the demo `OpenCloth_PBD_SelfCollision_CCD` does; see [[PBD Self-Collision with CCD]].
* **Recover from crossings** by finding the intersecting regions and resolving them in the right direction: D. Baraff, A. Witkin and M. Kass, *Untangling Cloth*, SIGGRAPH 2003, or P. Volino and N. Magnenat-Thalmann, *Resolving Surface Collisions through Intersection Contour Minimization*, SIGGRAPH 2006.

## References

* M. Müller, B. Heidelberger, M. Hennix and J. Ratcliff, *Position Based Dynamics*, 2006
* M. Teschner, B. Heidelberger, M. Müller, D. Pomeranets and M. Gross, *Optimized Spatial Hashing for Collision Detection of Deformable Objects*, VMV 2003
* R. Bridson, R. Fedkiw and J. Anderson, *Robust Treatment of Collisions, Contact and Friction for Cloth Animation*, SIGGRAPH 2002
* D. Baraff, A. Witkin and M. Kass, *Untangling Cloth*, SIGGRAPH 2003

_Last modified: 11 December 2026_
