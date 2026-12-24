The contact benchmark scenes (#64) are five standard scenes from the cloth collision literature, the same for every method, so that their contact handling can be compared while 0.5 changes it. They are in the core (`opencloth/contact_scenes.h`), in the **scene** menu of both apps for every CPU method (meshless FEM runs the 0.1 scene only, the GPU methods scenes 1, 2 and 4, see *The GPU methods* below; [in the browser](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?scene=3&method=14) `web/app/contact_scenes.js`), and as scenes 11 to 15 of the [self-collision page](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html?scene=11), stepped there by its PBD. `bench_solvers` runs them all as its part E:

```
cmake -S core -B build-core -DOPENCLOTH_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-core --config Release --target bench_solvers
build-core/bench_solvers --part E --csv out           # about two hours, 20 minutes of it ESIC's twist
build-core/bench_solvers --part E --skip-scene 5      # without the layers: about 75 minutes
build-core/bench_solvers --part E --scene 3 --method VBD   # one scene, the methods named VBD...
OpenCloth_App --scene 2 --method 8                     # scene 2 with XPBD in the app
```

## The scenes

| Scene | What happens | What it tests |
|---|---|---|
| 1 Drape on a sphere | A 2 m cloth falls flat onto a sphere of 0.5 m radius whose centre is 1 m above the ground, and settles round it in folds; friction 0.3; 5 s | contact with a curved obstacle, folds |
| 2 Cloth on a rotating sphere | A 2 m cloth falls onto a sphere of 0.5 m radius resting on the ground, from 20 cm above its top; the sphere spins up to 3 rad/s about the vertical over a second from 1.5 s; friction 0.8 with the sphere, 0.3 with the ground; 8 s (the sphere turns 1031°) | friction with a moving surface winding the cloth round it against friction with the ground holding its hem back (Bridson, Fedkiw and Anderson 2002, figure 2) |
| 3 Twisted cloth | A ribbon 1 m long and 25 cm wide (40 × 10 quads), held at its ends, which turn opposite ways about its length where they are, half a turn each in 8 s (a full turn between them); the ribbon narrows in the middle and folds onto itself | self-contact under twist (Selle, Su, Irving and Fedkiw 2009 twist a cloth with a rotating cylinder) |
| 4 Cloth through a funnel | A 1 m cloth falls flat into a funnel, an open cone 1.6 m across at the top with a 50 cm neck (a triangle mesh collider), nothing held: it slides down the wall, takes the funnel's shape and crumples through the neck in layers; friction 0.1; 7 s | many layers squeezed together, a thin wall caught on the way (Harmon, Vouga, Tamstorf and Grinspun 2008 shove cloth through a narrow funnel) |
| 5 Layers on a rotating sphere | Three 2 m cloths, each turned 15° from the one below and 6 cm above it, fall onto scene 2's sphere, which spins up after 1.5 s; 8 s | cloth resting on cloth: three times the particles, the layers' contacts carrying the drag, the bottom layer pressed against the obstacles |

![The five scenes with VBD in the app: the drape after 5 s, the cloth wound round the spinning sphere after 6 s, the twisted ribbon after 8 s, the cloth through the funnel after 5 s, the three layers after 6 s (red, blue, yellow)](images/contact-scenes.jpg)

![Scene 5 on the self-collision page after 5 s: the three layers, red, blue and yellow, on the spinning sphere](images/contact-layers.jpg)

The cloth is 200 g/m², 20 quads per side (the apps' default), and keeps 2 cm off the sphere and the funnel. It is softer than the 0.1 demos' cloth: every method's bending is scaled by 0.001 and its shear springs by 0.01 (`ContactScene::Soften`; the app's sliders keep their values); with the demos' stiffness it stood like a rubber sheet. In the app the layers are drawn red, blue and yellow, so that one through another shows.

Every method runs as the app runs it, with the app's defaults and its [[Collision]] pass on, as the scenes turn it on: self-collision (thickness 1 cm, at most a fifth of the cloth's spacing; friction 0.3 between layers) and CCD (2 resolve passes, then rigid impact zones, then the fail-safe).

* The **position-based** methods (PBD, XPBD, SBD, VBD, AVBD, PD, ESIC) run it in every substep on their end positions; PBD, XPBD and SBD with predictive contacts (#34), kept inside their iterations. PBD and SBD take ten substeps here (one a frame in the 0.1 scene), and PBD runs on XPBD's springs, as soft as XPBD's cloth.
* The **force-based** ones (explicit, midpoint, RK4, semi-implicit, Verlet, implicit, IMEX, corotated FEM) keep their layers apart with impulses on the velocities in every substep (Bridson et al. 2002), the close pairs gathered again every 8 substeps, and run the CCD once a frame on the frame's motion. Implicit Euler, corotated FEM and IMEX take 16 substeps here (their contacts are outside their solves; IMEX's filter needs them with light particles); IMEX applies the springs' damping exactly per spring and has no angular momentum correction here ([[IMEX Integration]]).
* **IPC** ([[Incremental Potential Contact]]) has no collision pass: its barrier and line search keep the cloth apart, 2 substeps.

The held particles of the ribbon are moved within each substep (`ContactScene::HoldAt`), so that the collision detection sees their motion.

The numbers below are from one run of scenes 1 to 4 on 22 December 2026 on a 2-core cloud machine (double precision, GCC, Release), with IMEX's, PBD's and SBD's rows from 23 December after their fixes, and the layers (scene 5) run on 23 December.

## Crossings and impact zones

**No method's cloth passes through itself, at any frame of any scene, and none blows up**: the edge–triangle pairs that cross (`CountIntersections`) are 0 at every frame for every method, and the last fail-safe put no particle back anywhere. Where the resolve passes left pairs crossing, rigid impact zones (#36) took them: the particles moved in zones, summed over every substep of the run:

| Method | Drape | Rotating sphere | Twist | Funnel |
|---|---|---|---|---|
| explicit Euler | 0 | 0 | 0 | 0 |
| midpoint (RK2) | 0 | 0 | 0 | 0 |
| Runge-Kutta (RK4) | 0 | 0 | 0 | 0 |
| semi-implicit Euler | 0 | 0 | 0 | 0 |
| Verlet | 0 | 0 | 0 | 0 |
| implicit Euler | 0 | 0 | 0 | 0 |
| IMEX | 0 | 0 | 0 | 0 |
| corotated FEM | 0 | 0 | 0 | 0 |
| PBD | 0 | 0 | 0 | 0 |
| XPBD | 0 | 0 | 0 | 0 |
| SBD | 0 | 0 | 0 | 0 |
| VBD | 0 | 0 | 0 | 0 |
| VBD (StVK) | 0 | 0 | 98 | 162 |
| AVBD | 0 | 0 | 0 | 0 |
| PD | 0 | 0 | 0 | 0 |
| PD (strain) | 0 | 0 | 15 | 0 |
| ESIC | 0 | 0 | 0 | 0 |
| IPC | 0 | 0 | 0 | 0 |

Before the collision pass, the eight force-based methods and SBD had no self-collision in these scenes, and their cloth passed through itself in every scene: up to 3138 crossings on the rotating sphere, 5805 in the layers, 39011 for SBD in the funnel. Before the force-based methods gathered their close pairs again within the frame, implicit Euler's twist needed 372 particles in zones and corotated FEM's 26; now none do. IMEX's twist, in this run 3367 particles in zones, needs none since its fix of 23 December (below).

## Time and stretch

The time per 1/60 s frame and the largest stretch of a warp or weft edge at the end.

| Method | Drape | Rotating sphere | Twist | Funnel |
|---|---|---|---|---|
| explicit Euler | 11.9 ms, 1.6 % | 12.4 ms, 2.5 % | 159 ms, 7.6 % | 93.5 ms, 0.8 % |
| midpoint (RK2) | 12.9 ms, 1.4 % | 13.4 ms, 1.5 % | 167 ms, 7.4 % | 89.6 ms, 0.7 % |
| Runge-Kutta (RK4) | 15.2 ms, 1.5 % | 15.9 ms, 1.5 % | 220 ms, 7.5 % | 87.6 ms, 0.9 % |
| semi-implicit Euler | 11.3 ms, 1.5 % | 11.7 ms, 1.3 % | 49.1 ms, 7.7 % | 39.3 ms, 0.6 % |
| Verlet | 11.2 ms, 1.6 % | 11.2 ms, 1.3 % | 50.7 ms, 8.1 % | 39.5 ms, 0.5 % |
| implicit Euler | 15.6 ms, 1.8 % | 15.0 ms, 2.0 % | 29.6 ms, 13.4 % | 49.4 ms, 3.9 % |
| IMEX | 9.6 ms, 1.6 % | 10.1 ms, 1.7 % | 19.2 ms, 10.6 % | 27.0 ms, 2.3 % |
| corotated FEM | 21.4 ms, 3.4 % | 19.7 ms, 1.9 % | 29.5 ms, 13.1 % | 50.6 ms, 5.2 % |
| PBD | 26.0 ms, 1.6 % | 21.4 ms, 1.7 % | 34.0 ms, 11.8 % | 39.8 ms, 0.1 % |
| XPBD | 26.9 ms, 1.2 % | 26.1 ms, 1.3 % | 40.6 ms, 14.2 % | 47.3 ms, 0.0 % |
| SBD | 35.4 ms, 0.1 % | 41.0 ms, 0.1 % | 57.2 ms, 5.6 % | 50.7 ms, 0.0 % |
| VBD | 31.3 ms, 1.1 % | 30.5 ms, 1.1 % | 51.4 ms, 8.6 % | 85.0 ms, 0.8 % |
| VBD (StVK) | 62.5 ms, 1.4 % | 59.0 ms, 1.8 % | 89.3 ms, 88.9 % | 221 ms, 0.7 % |
| AVBD | 64.1 ms, 0.2 % | 61.4 ms, 0.1 % | 93.0 ms, 13.9 % | 105 ms, 0.0 % |
| PD | 28.2 ms, 1.2 % | 27.3 ms, 0.8 % | 52.2 ms, 14.2 % | 42.2 ms, 0.0 % |
| PD (strain) | 33.0 ms, 2.9 % | 53.3 ms, 1.9 % | 56.0 ms, 79.0 % | 70.9 ms, 0.3 % |
| ESIC | 32.5 ms, 0.1 % | 32.0 ms, 0.2 % | 2642 ms, 25.5 % | 48.4 ms, 0.0 % |
| IPC | 16.9 ms, 1.1 % | 67.7 ms, 3.0 % | 40.9 ms, 7.1 % | 24.5 ms, 0.0 % |

* **The twisted ribbon stays a twisted rope.** Every force-based method now keeps it within 8 % (explicit, midpoint, RK4, semi-implicit, Verlet) or 11 to 13 % (IMEX, corotated FEM, implicit Euler); in the last run implicit Euler ended it 69 % stretched, corotated FEM 74 %, and explicit Euler and IMEX blew up. What changed: the close pairs gathered again every 8 substeps (once a frame they went stale over a hundred-odd substeps, and the tightening twist crumpled), 16 substeps for implicit Euler and corotated FEM, and IMEX's fixes ([[IMEX Integration]]). IPC, with no collision pass at all, ends it at 7.1 %, at 41 ms a frame.
* **IPC costs about what the force-based methods do with the collision pass**: 17 ms on the drape (they take 11 to 21), 24 ms on the funnel (the cheapest there), but 68 ms on the rotating sphere, second only to SBD: its friction contacts with the spinning sphere take more Newton iterations.
* **The collision pass costs more than the solvers.** Semi-implicit Euler takes 11 ms a frame on the drape with it, XPBD 27 ms (about 1 ms on the solver comparison's scene without it, [[Solver Comparison]]).
* **A rigid impact zone can stretch the cloth round it.** The zone moves as one body and its neighbours outside it do not follow: VBD (StVK) and PD (strain), whose zones took the twist's crossings, end it 89 % and 79 % stretched.
* **ESIC takes 2.6 s a frame on the twisted ribbon.** Its warp and weft edges cannot stretch, and with the ends turned half a turn apart where they are, an edge from corner to corner would need 3 % more length (√(1 + 0.25²) m): its projection does not converge, so it takes its steps again in halves. This is the one scene that asks the impossible of an inextensible cloth.

## Obstacles, friction and getting through

The deepest any particle went into the ground, a sphere or the funnel (and in which scenes, from 0.3 cm), how far the cloth's corners turned with the spinning sphere, and how much of the cloth got below the funnel's neck.

| Method | Deepest into an obstacle | Corners turned with the sphere (of 1031°) | Cloth below the funnel's neck |
|---|---|---|---|
| explicit Euler | 0.0 cm | 1010° | 100 % |
| midpoint (RK2) | 0.0 cm | 1014° | 100 % |
| Runge-Kutta (RK4) | 0.0 cm | 1015° | 100 % |
| semi-implicit Euler | 0.0 cm | 1004° | 100 % |
| Verlet | 0.0 cm | 1002° | 100 % |
| implicit Euler | 0.1 cm | 1028° | 100 % |
| IMEX | 0.1 cm | 1028° | 100 % |
| corotated FEM | 0.1 cm | 1003° | 100 % |
| PBD | 0.0 cm | 1031° | 100 % |
| XPBD | 0.1 cm | 944° | 100 % |
| SBD | 0.0 cm | 1031° | 100 % |
| VBD | 0.0 cm | 1029° | 100 % |
| VBD (StVK) | 2.7 cm (funnel) | 1026° | 100 % |
| AVBD | 0.0 cm | 1027° | 100 % |
| PD | 0.1 cm | 1030° | 100 % |
| PD (strain) | 0.1 cm | 27° | 100 % |
| ESIC | 0.2 cm | 1030° | 100 % |
| IPC | 0.0 cm | 1031° | 100 % |


* **The cloth stays out of the obstacles**: at most 0.2 cm in, but VBD (StVK)'s 1.8 cm in the funnel.
* **The spinning sphere winds the cloth round it** for every method but PD (strain): IPC's, PBD's and SBD's corners turn with it all the way (1031°), the others' 944° to 1030°. PBD's turned 28° in the last run and 285° with predictive contacts and its damping per 1/60 s; the rest was its velocity damping, the 0.1 demo's 0.98 a frame, which slowed the cloth turning with the sphere more than the friction gave back. Without it in the contact scenes (#38; Müller et al.'s damping towards the rigid motion stays) PBD's cloth turns 939°, as XPBD's (944°); friction inside the iterations was not needed (tried, it held the hem as if glued). SBD, which shares PBD's damping, turns 367° (252° with it): its inextensible cloth's hem catches on the ground or not, and between 320° and 850° depending on its iterations.
* **Every method's cloth gets through the funnel.** IMEX's did not in this run's first pass (0 %): its cloth stood in the cone stiff as a card. Its filter treats folding like stretching, and with the scene's light particles at eight substeps it smoothed the folding away; the damping it then had in the filter, the same in every direction, held it too. With the damping applied exactly per spring and 16 substeps (23 December, the IMEX rows above), all of it gets through. See [[IMEX Integration]].

## The GPU methods

Since #75 the three GPU methods run scenes 1, 2 and 4 in both apps: the ground, the spinning sphere and the funnel (a distance field in a 3D texture) are one piece of GLSL for all of them (`shaders/collision/obstacles.glsl`), with Coulomb's friction on the whole push as the CPU methods' (#38). They have no self-collision yet (#76), so their cloth can pass through itself, and the twisted ribbon and the layers wait for it. `OpenCloth_App --gpu-bench --method N --scene S` measures them as `bench_solvers --part E` does the CPU methods, the time by the GPU's own timer. On an NVIDIA GeForce RTX 2080 (Windows, Release; 23 December 2026):

| Method | Drape | Rotating sphere | Funnel |
|---|---|---|---|
| GPU PBD | 3.4 ms, 0.8 %, 56 crossings at most, 0 at the end | 3.2 ms, 0.7 %, 47 / 0, **1038°** | 3.5 ms, 0.6 %, 6150 / 1481, **100 %** |
| GPU Mass Spring Verlet | 0.8 ms, 3.2 %, 18 / 0 | 1.1 ms, 2.9 %, 0 / 0, **964°** | 2.0 ms, 1.2 %, 2333 / 1449, **100 %** |
| GPU Implicit Euler | 68.2 ms, 2.3 %, 22 / 0 | 65.9 ms, 1.8 %, 9 / 0, **1034°** | 66.3 ms, 0.7 %, 1380 / 479, **100 %** |

Each cell: the time per frame, the largest stretch at the end, the crossings at most and at the end, and the scene's measure (the corners' turn, of the sphere's 1031°; the share below the funnel's neck). Nothing went into the ground or the sphere (0.0 cm).

* **Contact and friction hold**: the cloth stays on the spinning sphere and turns with it (964° to 1038°, as the CPU methods' 944° to 1031°), and all of it goes through the funnel.
* **Without self-collision the cloth crosses itself** where it folds: a few dozen edges at most on the drape and the sphere, thousands in the funnel's neck, where it crumples. #76 adds the GPU self-collision.
* **The times are not the CPU table's** (a desktop GPU against a 2-core cloud machine, and no collision pass): GPU PBD and GPU Mass Spring Verlet take 1 to 3.5 ms a frame. GPU Implicit Euler takes 66 ms: in a contact scene it runs 16 substeps (as the CPU implicit Euler) of 50 conjugate gradient iterations, each a product, a reduction of 5 passes and an update, about 6000 passes a frame, and at this size a pass costs its overhead, about 10 µs, whatever it computes. Fewer iterations, an early stop read back now and then, or one pass doing more are the ways down (to look at with #77's linear algebra).

## Layers

Three 2 m cloths, each turned 15° from the one below, on the spinning sphere of scene 2 (8 s; run on 23 December 2026, after the fixes above, with PBD's and SBD's damping of #38; the position-based methods' rows again after their friction fix below, with the times of the first run):

| Method | ms per frame | Largest stretch | Deepest into the sphere or ground | Corners turned (of 1031°) |
|---|---|---|---|---|
| explicit Euler | 157 | 10.1 % | 0.0 cm | 988° |
| midpoint (RK2) | 159 | 7.3 % | 0.0 cm | 987° |
| Runge-Kutta (RK4) | 167 | 8.2 % | 0.0 cm | 983° |
| semi-implicit Euler | 132 | 4.6 % | 0.0 cm | 952° |
| Verlet | 127 | 5.4 % | 0.0 cm | 940° |
| implicit Euler | 142 | 5.0 % | 0.0 cm | 997° |
| IMEX | 124 | 4.7 % | 0.1 cm | 1025° |
| corotated FEM | 155 | 3.7 % | 0.0 cm | 954° |
| PBD | 242 | 1.9 % | 0.0 cm | 239° |
| XPBD | 282 | 2.4 % | 0.0 cm | 952° |
| SBD | 253 | 2.4 % | 0.0 cm | 729° |
| VBD | 324 | 2.1 % | 0.1 cm | 713° |
| VBD (StVK) | 479 | 4.9 % | 0.0 cm | 1001° |
| AVBD | 458 | 0.1 % | 0.0 cm | 563° |
| PD | 344 | 1.7 % | 0.0 cm | 987° |
| PD (strain) | 392 | 4.8 % | 0.0 cm | 984° |
| ESIC | 299 | 1.0 % | 0.0 cm | 974° |
| IPC | 729 | 7.4 % | 0.0 cm | 1010° |

* **No method's layers pass through each other or themselves**, at any frame, and no particle ends in an impact zone.
* **The force-based methods, VBD (StVK) and IPC wind all three layers round the sphere together** (940° to 1025°); VBD and AVBD part of the way (713° and 563°).
* **The position-based methods' layers slid off the sphere in the first run** (PBD, XPBD, SBD, PD, PD (strain), ESIC: −30° to 24°). Their friction with the sphere went with how far a particle was inside it before their iterations, and between the layers with how far a pair was inside the thickness: the weight of the layers above, which presses the lower ones together and onto the sphere through the iterations' and the self-collision's pushes, added none. Müller et al.'s PBD paper leaves friction to the velocity update, "according to friction and restitution coefficients"; the normal force of position-based friction is the whole push of the constraint (as in Macklin et al. 2014). Counting it, the pushes out of the sphere over the iterations and those of the self-collision, and each pair's pushes apart up to a thickness (more is a fold crushed in the funnel's neck, which held VBD (StVK)'s cloth above it), the layers wind round: XPBD 952°, PD 987°, PD (strain) 984°, ESIC 974°, SBD 729°. PBD's turn 239°, and between 239° and 743° with its iterations: its cloth on the sphere is on the edge of sliding. The fix also turned SBD's single cloth (scene 2) 1031° instead of 367°, and PBD's 1031° instead of 939°.
* **The layers cost the most**: 124 to 167 ms a frame for the force-based methods, 240 to 480 for the position-based ones, 729 for IPC (1323 particles, three times scene 2's).

_Last modified: 23 December 2026_
