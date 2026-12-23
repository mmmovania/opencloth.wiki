The contact benchmark scenes (#64) are five standard scenes from the cloth collision literature, the same for every method, so that their contact handling can be compared while 0.5 changes it. They are in the core (`opencloth/contact_scenes.h`), in the **scene** menu of both apps for every CPU method (the GPU methods and meshless FEM run the 0.1 scene only; [in the browser](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html?scene=3&method=14) `web/app/contact_scenes.js`), and as scenes 11 to 15 of the [self-collision page](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html?scene=11), stepped there by its PBD. `bench_solvers` runs them all as its part E:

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

The numbers below are from one run on 22 December 2026 on a 2-core cloud machine (double precision, GCC, Release), with `--skip-scene 5`: the layers were not run again, see *Layers* below.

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
| PBD | 29.8 ms, 1.7 % | 38.2 ms, 0.6 % | 43.3 ms, 11.7 % | 70.2 ms, 0.3 % |
| XPBD | 26.9 ms, 1.2 % | 26.1 ms, 1.3 % | 40.6 ms, 14.2 % | 47.3 ms, 0.0 % |
| SBD | 46.8 ms, 0.1 % | 76.0 ms, 0.1 % | 77.2 ms, 5.6 % | 114 ms, 0.1 % |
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
| PBD | 0.0 cm | 285° | 100 % |
| XPBD | 0.1 cm | 944° | 100 % |
| SBD | 0.0 cm | 252° | 100 % |
| VBD | 0.0 cm | 1029° | 100 % |
| VBD (StVK) | 1.8 cm (funnel) | 1026° | 100 % |
| AVBD | 0.0 cm | 1027° | 100 % |
| PD | 0.1 cm | 1030° | 100 % |
| PD (strain) | 0.1 cm | 27° | 100 % |
| ESIC | 0.2 cm | 1030° | 100 % |
| IPC | 0.0 cm | 1031° | 100 % |


* **The cloth stays out of the obstacles**: at most 0.2 cm in, but VBD (StVK)'s 1.8 cm in the funnel.
* **The spinning sphere winds the cloth round it** for every method but PBD, SBD and PD (strain): IPC's corners turn with it all the way (1031°), the others' 944° to 1030°. PBD's and SBD's now turn 285° and 252° (28° and 2° in the last run): predictive contacts keep their obstacles' contacts inside the iterations, and the damping is per 1/60 s, so ten substeps no longer damp ten times as much. Their friction is still applied after the iterations; inside them it held the hem as if glued (reverted), and real friction there needs the contacts' normal forces, which PBD does not have.
* **Every method's cloth gets through the funnel.** IMEX's did not in this run's first pass (0 %): its cloth stood in the cone stiff as a card. Its filter treats folding like stretching, and with the scene's light particles at eight substeps it smoothed the folding away; the damping it then had in the filter, the same in every direction, held it too. With the damping applied exactly per spring and 16 substeps (23 December, the IMEX rows above), all of it gets through. See [[IMEX Integration]].

## Layers

Scene 5 (three layers, about 45 minutes of the run) was not run again (`--skip-scene 5`). In the last run, before predictive contacts, the regathering and IMEX's fixes, no method's cloth crossed itself there either; the force-based methods, VBD (StVK) and VBD wound the layers round the sphere together (713° to 1001°), while the bottom layer of XPBD, PD and ESIC stayed on the sphere and the upper ones slid off it.

## What comes next

0.5 has its pieces in both apps ([[Roadmap]]): rigid impact zones (#36), predictive contacts (#34), untangling (#37), the regathered velocity-level self-collision and incremental potential contact (#66). Left: PBD's friction on the spinning sphere (#38), and the layers to run again.

_Last modified: 23 December 2026_
