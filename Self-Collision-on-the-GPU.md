The GPU methods keep the cloth off itself in the contact scenes (#76), as the CPU methods' collision pass does, in GLSL fragment shaders written once for both apps (`shaders/collision/`). This page covers the broad phase (which pairs of primitives may touch) and GPU PBD's pushes apart. The CPU side is on [[Collision]] and [[PBD Self-Collision]].

* **C++:** `demos/common/gpu_self_collision.h` (the passes), `gpu_blocks.h` (`BoxHash`, the sort and the lower bound); GPU PBD in the C++ app.
* **Web:** `web/app/gpu_method.js` (GPU PBD), `web/app/gpu_blocks.js` (`BoxHash`).
* **Checks:** `OpenCloth_GpuChecks` and `web/test_gpu_blocks.html` run contact scene 5's three layers, shaken so that they come close, through one push apart and the friction on the GPU, and compare the result with `opencloth::SelfCollision` in its Jacobi form on the CPU.

## The contacts

A contact is a vertex closer than the thickness to a triangle that is not its own, or an edge closer than the thickness to an edge that shares no particle with it (`proximity.glsl`, the CPU's `proximity.cpp` line for line). Each contact's side comes from where the pair was at the step's start. A fragment writes only its own particle, so every particle finds all the contacts it is in and adds up its share (`self_contacts.glsl`). It meets them in three roles:

1. as the **vertex**, against triangles near it;
2. as a **triangle's corner**, its own triangles against vertices near them;
3. as an **edge's end**, its own edges against edges near them.

**Searched once a substep.** As the CPU gathers its pairs once (`Gather`) and then loops over them (`ApplyGathered`), one pass searches (`self_gather.frag`) and keeps each particle's contacts as codes in four textures: their number, then up to 15 codes, each the role, which of the particle's own triangles or edges, and the other primitive, (other × 8 + own) × 4 + role. The passes after it test those contacts again from the same gathered positions (`gathered_contacts`): the same contacts, in the same order, so the same sums, for one proximity test each instead of a search. A particle in more than 15 contacts searches again in those passes. (Before, the 4 pushes and the friction each searched from scratch: five searches a substep for the same contacts.)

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

## Passes

GPU PBD, once a frame: a copy of the positions, the entries (1 pass), the bitonic sort (136 passes for scene 5's 1,323 particles: 48 × 1,323 entries in a 256 × 256 texture) and the lower bound (1 pass). In each substep, after the solver: a copy of the positions, the search (one pass into four textures), `iterations` pushes apart (4 by default) and the friction. The 3D distance field is on texture unit 15 and the search's codes on units 8 to 11, so that a pass can read them, the hash and the boxes at once.

## References

1. M. Teschner, B. Heidelberger, M. Müller, D. Pomeranets and M. Gross, **"Optimized Spatial Hashing for Collision Detection of Deformable Objects"**, *Vision, Modeling, and Visualization (VMV) 2003*, pp. 47–54 ([PDF](https://cgweb.informatik.uni-freiburg.de/publications/2003_VMV_collisionDetectionHashing.pdf)): primitives entered into the cells of a hashed grid by their bounding boxes, and the choice of cell size.
2. K. E. Batcher, **"Sorting networks and their applications"**, *AFIPS Spring Joint Computer Conference* 1968, pp. 307–314: the bitonic sort.
3. R. Bridson, R. Fedkiw and J. Anderson, **"Robust Treatment of Collisions, Contact and Friction for Cloth Animation"**, SIGGRAPH 2002: the CPU collision pass these passes follow (proximity, thickness, friction between the layers).

_Last modified: 24 December 2026_
