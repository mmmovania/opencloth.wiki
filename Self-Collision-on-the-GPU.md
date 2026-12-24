The GPU methods keep the cloth off itself in the contact scenes (#76), as the CPU methods' collision pass does, in GLSL fragment shaders written once for both apps (`shaders/collision/`). This page covers the broad phase (which pairs of primitives may touch), GPU PBD's pushes apart on the positions, and the force-based GPU methods' self-collision on the velocities. The CPU side is on [[Collision]] and [[PBD Self-Collision]].

* **C++:** `demos/common/gpu_self_collision.h` (the passes), `gpu_blocks.h` (`BoxHash`, the sort and the lower bound); GPU PBD in the C++ app.
* **Web:** `web/app/gpu_method.js` (GPU PBD), `web/app/gpu_blocks.js` (`BoxHash`).
* **Checks:** `OpenCloth_GpuChecks` and `web/test_gpu_blocks.html` run contact scene 5's three layers, shaken so that they come close, through one push apart and the friction on the GPU, and compare the result with `opencloth::SelfCollision` in its Jacobi form on the CPU.

## The contacts

A contact is a vertex closer than the thickness to a triangle that is not its own, or an edge closer than the thickness to an edge that shares no particle with it (`proximity.glsl`, the CPU's `proximity.cpp` line for line). Each contact's side comes from where the pair was at the step's start. A fragment writes only its own particle, so every particle finds all the contacts it is in and adds up its share (`self_contacts.glsl`). It meets them in three roles:

1. as the **vertex**, against triangles near it;
2. as a **triangle's corner**, its own triangles against vertices near them;
3. as an **edge's end**, its own edges against edges near them.

**Searched once a substep.** As the CPU gathers its pairs once (`Gather`) and then loops over them (`ApplyGathered`), one pass searches (`self_gather.frag`) and keeps each particle's contacts as codes: their number, then up to 31 codes in the 8 layers of one texture array on the desktop (the search draws all 8 at once, each layer attached with `glFramebufferTextureLayer`; readers fetch layer k / 4 with one `sampler2DArray`), up to 15 in four textures in the web app (three.js cannot draw into an array's layers: `#define LIST_TEXTURES` before the same shaders), each the role, which of the particle's own triangles or edges, and the other primitive, (other × 8 + own) × 4 + role. The passes after it test those contacts again from the same gathered positions (`gathered_contacts`): the same contacts, in the same order, so the same sums, for one proximity test each instead of a search. A particle in more contacts than its lists hold searches again in those passes; with 15, the crowded particles of a pile or a sphere scene (up to 91 contacts in the checks) did so in every pass, which 31 makes rare. `OpenCloth_App --gpu-bench` prints the most contacts on one particle and the most particles over the lists, read through a pixel buffer one search later so that the GPU never waits for it. (Before, the 4 pushes and the friction each searched from scratch: five searches a substep for the same contacts.)

The pushes apart (`self_push.frag`) and the friction between the layers (`self_friction.frag`) then take the mean of what the particle's contacts ask. That is the Jacobi form of the CPU's `SelfCollision::ApplyGathered` and `ApplyGatheredFriction`, which the CPU also has (its `jacobi` option) so that the two can be checked against each other.

## The broad phase: a hash of boxes

"Near" is decided as the CPU's `HashBroadPhase` decides it, after Teschner et al. [1]: a bounding box for every primitive, and a spatial hash of the boxes.

* **The boxes** (`boxes.glsl`, as `ParticleBoxes` and `PrimitiveBoxes`): a particle's box spans its positions in two textures, the start and the end of the step, grown by a margin. A triangle's box joins its three particles' boxes, an edge's its two. GPU PBD builds the hash once a frame, so a particle's box is its position at the frame's start, grown by the thickness and by the 0.3 of a spacing it may move in a frame.
* **The cells:** space in cubes of one side, each cube hashed to a slot (`hash.glsl`, the hash of the CPU's `SpatialHash`). The side is the widest box's, a triangle's (a quad's diagonal stretched up to 50 %, plus the margins). So a box overlaps at most 2 × 2 × 2 cells.
* **Building it** (`box_keys.frag`): every primitive writes 8 entries, one for each of the cells from its box's lowest one: (key, value) with key = slot × 3 + kind (0 vertices, 1 triangles, 2 edges) and value = primitive × 8 + which corner. An entry past the box's last cell on some axis, or for a triangle or edge that does not exist (a grid's last column or row), gets a key above all the others. That is 48 entries a particle: its own 8, its 2 triangles' 16 and its 3 edges' 24. The bitonic sort orders them by key, and a lower bound gives each key's first entry, as for the particles' hash.
* **A query** visits the cells its box overlaps and, in each, the run of entries of the kind it wants. The search scans the cells round the particle's own triangles once for its three roles (its own box and its edges' boxes lie inside its triangles'), testing each entry against its own box, triangles or edges as the kind asks. Two things keep every pair to a single test:
  - an entry entered from another cell that hashes to the same slot is skipped: its own cell is its box's lowest plus its corner;
  - a pair of boxes that share several cells is taken only in the cell of the lowest corner of their overlap.

  So, as with the CPU's stamps, each pair whose boxes overlap reaches the proximity test once.

Before this, the GPU hashed the particles themselves into cells about 4.3 spacings wide (two stretched quad diagonals, the thickness and the motion), so that the 27 cells round a particle held everything its triangles and edges could touch. Every particle there, about 1,500 in contact scene 5, went through all the proximity tests. Now only the primitives whose boxes overlap do. The contacts found are the same, so the checks against the CPU do not change.

## The force-based methods: on the velocities

GPU Mass Spring Verlet, Explicit and Semi-implicit Euler, Midpoint, RK4, Implicit Euler and IMEX keep the layers apart as the CPU's force-based methods do: on the velocities, after Bridson, Fedkiw and Anderson [3] (`CollisionPass::GatherAhead` and `ApplyVelocities`, run by the apps' `ClothMethod`). The passes are `gpu_self_collision.h`'s velocity mode in C++ and `VelocitySelf` in `gpu_method.js`, hooked into each solver's substeps.

1. **Gathering ahead,** at the frame's start and again every `regather` substeps (8, or a frame's substeps over 8 when fewer, so at least eight times a frame), at the substep's start:
   - `self_ahead.frag` writes where the particles are and where their velocities and gravity take them over the frame (or twice the interval to the next gather): x + span v − (0, 9.81 span² / 2, 0); for Verlet the velocity is (x − x_prev) / h;
   - the box hash of those paths, each particle's box spanning both positions grown by twice the thickness (`GatherAhead`'s margin);
   - the search (`self_gather.frag`): the pairs within twice the thickness at the predicted positions, their side from where they start; their codes kept, as above.
2. **The sweeps,** after each substep's solver and strain limiting: 4 passes of `self_velocity.frag`, the CPU's 4 Jacobi sweeps. For each kept pair the particle is in, its closest points and normal are found again where the pair is now, the side from the substep's start (`self_contacts.glsl`'s `evaluate_now`). If it is closer than the thickness, it should end at the thickness; one that started inside comes out over `separation_time` (0.02 s). Its approach along the normal stops, inelastic, its sliding is slowed by Coulomb friction (up to the friction coefficient times the change), and its positions move to match, both shared in proportion to w / m. Each particle takes the mean over its pairs of the velocity change and of the move. The sweeps write positions and velocities together; Verlet's velocities are kept for the sweeps and dropped after, as the CPU's `CollideSelf` with x_last does.

The CPU's fail-safe at the step's end (CCD over the step's motion) is not on the GPU yet (#83), as for GPU PBD. `OpenCloth_GpuChecks` and `web/test_gpu_blocks.html` run contact scene 5's three layers moving towards each other through the gathering and the 4 sweeps, and compare the positions and velocities with `CollisionPass::ApplyVelocities` on the CPU.

The paths' boxes are as long as the paths, so the cells are too: the cell allows each particle 0.3 of a spacing a frame, as GPU PBD's does.

## Passes

GPU PBD, once a frame: a copy of the positions, the entries (1 pass), the bitonic sort (136 passes for scene 5's 1,323 particles: 48 × 1,323 entries in a 256 × 256 texture) and the lower bound (1 pass). In each substep, after the solver: a copy of the positions, the search (one pass into the lists' 8 layers), `iterations` pushes apart (4 by default) and the friction. The force-based methods: a copy of the positions at each substep's start, the gathering ahead (the predicted positions, the box hash, the search) at the frame's start and every `regather` substeps, and 4 sweeps after each substep. The 3D distance field is on texture unit 15 and the desktop's codes array on unit 11, so that a pass can read them, the hash and the boxes at once.

## References

1. M. Teschner, B. Heidelberger, M. Müller, D. Pomeranets and M. Gross, **"Optimized Spatial Hashing for Collision Detection of Deformable Objects"**, *Vision, Modeling, and Visualization (VMV) 2003*, pp. 47–54 ([PDF](https://cgweb.informatik.uni-freiburg.de/publications/2003_VMV_collisionDetectionHashing.pdf)): primitives entered into the cells of a hashed grid by their bounding boxes, and the choice of cell size.
2. K. E. Batcher, **"Sorting networks and their applications"**, *AFIPS Spring Joint Computer Conference* 1968, pp. 307–314: the bitonic sort.
3. R. Bridson, R. Fedkiw and J. Anderson, **"Robust Treatment of Collisions, Contact and Friction for Cloth Animation"**, SIGGRAPH 2002: the CPU collision pass these passes follow (proximity, thickness, friction between the layers).

_Last modified: 24 December 2026_
