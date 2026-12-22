The contact benchmark scenes (#64) are five standard scenes from the cloth collision literature, the same for every method, so that their contact handling can be compared while 0.5 changes it. They are in the core (`opencloth/contact_scenes.h`), in the C++ app's **scene** menu for every CPU method (the GPU methods and meshless FEM run the 0.1 scene only), and in the browser as scenes 11 to 15 of the [self-collision page](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html?scene=11), stepped there by its PBD with self-collision. `bench_solvers` runs them all as its part E:

```
cmake -S core -B build-core -DOPENCLOTH_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-core --config Release --target bench_solvers
build-core/bench_solvers --part E --csv out           # about two hours, 20 minutes of it ESIC's twist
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

Every method runs as the app runs it, with the app's defaults and its [[Collision]] pass on, as the scenes turn it on: self-collision (thickness 1 cm, at most a fifth of the cloth's spacing; friction 0.3 between layers) and CCD (2 resolve passes, then rigid impact zones, then the fail-safe). The position-based methods (PBD, XPBD, SBD, VBD, AVBD, PD, ESIC) run it in every substep on their end positions; PBD and SBD take ten substeps here (one a frame in the 0.1 scene). The force-based ones (explicit, midpoint, RK4, semi-implicit, Verlet, implicit, IMEX, corotated FEM) keep their layers apart with impulses on the velocities in every substep (Bridson et al. 2002) and run the CCD once a frame on the frame's motion. The held particles of the ribbon are moved within each substep (`ContactScene::HoldAt`), so that the collision detection sees their motion.

The numbers below are from one run on a 2-core cloud machine (double precision, GCC, Release).

## Crossings and impact zones

**No method's cloth passes through itself, at any frame of any scene**: the edge–triangle pairs that cross (`CountIntersections`) are 0 at every frame for every method that did not blow up, and the last fail-safe put no particle back anywhere. Where the resolve passes left pairs crossing, rigid impact zones (#36) took them: the particles moved in zones, summed over every substep of the run:

| Method | Drape | Rotating sphere | Twist | Funnel | Layers |
|---|---|---|---|---|---|
| explicit Euler | 0 | 0 | blew up | 0 | 0 |
| midpoint (RK2), RK4, semi-implicit Euler, Verlet | 0 | 0 | 0 | 0 | 0 |
| implicit Euler | 0 | 0 | 372 | 0 | 0 |
| IMEX | 0 | 0 | blew up | 8 | 0 |
| corotated FEM | 0 | 0 | 26 | 31 | 52 |
| PBD, XPBD, SBD, VBD, AVBD, PD, ESIC | 0 | 0 | 0 | 0 | 0 |
| VBD (StVK) | 0 | 0 | 98 | 162 | 0 |
| PD (strain) | 0 | 0 | 15 | 0 | 0 |

Before the collision pass, the eight force-based methods and SBD had no self-collision in these scenes, and their cloth passed through itself in every scene: up to 3138 crossings on the rotating sphere, 5805 in the layers, 39011 for SBD in the funnel. The fail-safe put back up to 8778 particles over a run (PBD's twist).

## Time and stretch

The time per 1/60 s frame and the largest stretch of a warp or weft edge at the end.

| Method | Drape | Rotating sphere | Twist | Funnel | Layers |
|---|---|---|---|---|---|
| explicit Euler | 4.7 ms, 1.6 % | 4.8 ms, 2.5 % | blew up | 56.6 ms, 2.4 % | 109 ms, 10.2 % |
| midpoint (RK2) | 5.6 ms, 1.4 % | 5.8 ms, 1.5 % | 91.9 ms, 9.1 % | 35.3 ms, 0.7 % | 112 ms, 8.0 % |
| Runge-Kutta (RK4) | 8.1 ms, 1.5 % | 8.3 ms, 1.5 % | 118 ms, 9.5 % | 39.2 ms, 1.1 % | 120 ms, 7.6 % |
| semi-implicit Euler | 3.8 ms, 1.6 % | 4.1 ms, 1.3 % | 26.8 ms, 7.8 % | 17.4 ms, 0.8 % | 83.7 ms, 3.6 % |
| Verlet | 3.8 ms, 1.6 % | 4.0 ms, 1.3 % | 25.9 ms, 9.1 % | 17.2 ms, 1.5 % | 79.8 ms, 5.0 % |
| implicit Euler | 4.6 ms, 4.6 % | 5.1 ms, 4.8 % | 8.3 ms, 68.6 % | 17.7 ms, 13.3 % | 68.4 ms, 25.2 % |
| IMEX | 4.1 ms, 2.7 % | 4.1 ms, 2.8 % | blew up | 29.8 ms, 14.5 % | 77.5 ms, 17.6 % |
| corotated FEM | 8.9 ms, 4.7 % | 7.0 ms, 2.4 % | 12.7 ms, 74.2 % | 11.8 ms, 1.2 % | 70.6 ms, 18.6 % |
| PBD | 35.9 ms, 0.0 % | 48.3 ms, 0.0 % | 56.1 ms, 17.8 % | 81.9 ms, 0.0 % | 371 ms, 0.1 % |
| XPBD | 27.6 ms, 1.3 % | 29.2 ms, 1.0 % | 41.2 ms, 14.2 % | 49.8 ms, 0.1 % | 425 ms, 0.1 % |
| SBD | 72.6 ms, 1.2 % | 120 ms, 1.4 % | 75.7 ms, 8.8 % | 89.7 ms, 0.1 % | 457 ms, 7.4 % |
| VBD | 31.8 ms, 1.1 % | 32.5 ms, 1.1 % | 51.4 ms, 8.6 % | 81.7 ms, 0.8 % | 396 ms, 2.1 % |
| VBD (StVK) | 63.9 ms, 1.4 % | 61.9 ms, 1.8 % | 88.7 ms, 88.9 % | 207 ms, 0.7 % | 527 ms, 4.9 % |
| AVBD | 64.9 ms, 0.2 % | 64.9 ms, 0.1 % | 94.7 ms, 13.9 % | 100 ms, 0.0 % | 601 ms, 0.1 % |
| PD | 29.4 ms, 1.2 % | 27.8 ms, 0.8 % | 53.2 ms, 14.2 % | 41.5 ms, 0.0 % | 458 ms, 1.7 % |
| PD (strain) | 34.5 ms, 2.9 % | 55.6 ms, 1.9 % | 57.1 ms, 79.0 % | 68.7 ms, 0.3 % | 552 ms, 4.0 % |
| ESIC | 32.6 ms, 0.1 % | 33.5 ms, 0.2 % | 2560 ms, 25.5 % | 46.9 ms, 0.0 % | 401 ms, 0.0 % |

* **The collision pass costs more than the solvers.** Semi-implicit Euler takes 4 ms a frame on the drape with it, XPBD 28 ms (0.95 ms on the solver comparison's scene without it, [[Solver Comparison]]). The layers, three cloths piled on the sphere with thousands of close pairs between them, take 370 to 600 ms a frame for the position-based methods, which run the pass in each of their substeps, and 68 to 120 ms for the force-based ones.
* **The twisted ribbon tore the force-based methods with position pushes.** Pushing close pairs apart once a frame, after a frame of many small substeps, stretched it 404 % (implicit Euler) to 1184 % (semi-implicit Euler), or blew it up. With the impulses on the velocities in each substep it stays within 8 to 10 % for semi-implicit Euler, Verlet, midpoint and RK4. Implicit Euler, with its 2 substeps, ends 69 % stretched.
* **A rigid impact zone can stretch the cloth round it.** The zone moves as one body and its neighbours outside it do not follow: corotated FEM, VBD (StVK) and PD (strain), whose zones took the twist's crossings, end it 74 to 89 % stretched. Before the zones, the fail-safe froze those particles where they started: implicit Euler then ended the twist 125 % stretched, and 69 % with the zones.
* **Explicit Euler and IMEX blow up on the twisted ribbon.** IMEX blows up there without any collision handling: its particles weigh 0.125 g, 64 times less than the 0.1 scene's, and it takes the springs' damping explicitly. Explicit Euler runs the ribbon without collision handling, but its springs go unstable after the contacts' sudden corrections.
* **ESIC takes 2.6 s a frame on the twisted ribbon.** Its warp and weft edges cannot stretch, and with the ends turned half a turn apart where they are, an edge from corner to corner would need 3 % more length (√(1 + 0.25²) m): its projection does not converge, so it takes its steps again in halves. This is the one scene that asks the impossible of an inextensible cloth.

## Obstacles, friction and getting through

The deepest any particle went into the ground, a sphere or the funnel (and in which scenes, from 0.3 cm), how far the cloth's corners turned with the spinning sphere (in the layers, every layer's corners), and how much of the cloth got below the funnel's neck.

| Method | Deepest into an obstacle | Corners turned with the sphere (of 1031°) | Corners turned, layers (of 1031°) | Cloth below the funnel's neck |
|---|---|---|---|---|
| explicit Euler | 0.1 cm | 1010° | 969° | 100 % |
| midpoint (RK2) | 0.1 cm | 1014° | 973° | 100 % |
| Runge-Kutta (RK4) | 0.0 cm | 1015° | 975° | 100 % |
| semi-implicit Euler | 0.1 cm | 1004° | 946° | 100 % |
| Verlet | 0.1 cm | 1002° | 918° | 100 % |
| implicit Euler | 0.4 cm (funnel, layers) | 966° | 827° | 100 % |
| IMEX | 2.5 cm (layers) | 1024° | 884° | 100 % |
| corotated FEM | 1.4 cm (layers) | 956° | 557° | 100 % |
| PBD | 0.2 cm | 28° | 28° | 100 % |
| XPBD | 0.1 cm | 1032° | -18° | 100 % |
| SBD | 0.2 cm | 2° | 1° | 100 % |
| VBD | 0.1 cm | 1029° | 713° | 100 % |
| VBD (StVK) | 1.8 cm (funnel) | 1026° | 1001° | 100 % |
| AVBD | 0.0 cm | 1027° | 563° | 100 % |
| PD | 0.2 cm | 1030° | -14° | 100 % |
| PD (strain) | 0.7 cm (layers) | 27° | 2° | 100 % |
| ESIC | 0.2 cm | 1030° | -30° | 100 % |

* **The cloth stays out of the obstacles.** The collision pass finds the obstacles' contacts again after its self-collision pushes, so that they cannot press a fold into the ground or a sphere: most methods' cloth goes at most 0.2 cm in (PBD's went up to 3.9 cm before). The exceptions are where layers or a crumpled cloth press hardest: IMEX's 2.5 cm and corotated FEM's 1.4 cm in the layers, PD (strain)'s 0.7 cm there, and VBD (StVK)'s 1.8 cm in the funnel.
* **The spinning sphere winds the cloth round it** for every method but PBD, SBD and PD (strain): their corners turn 2° to 28° of the sphere's 1031°, the others' 956° to 1032°. The ground has Coulomb friction for every method now, through the collision pass (PBD's, XPBD's and SBD's had none before). PBD and SBD apply the obstacles' friction once a substep, after their constraint iterations, and the next substep's iterations undo it: their cloth slides off the sphere onto the ground. Friction inside their iterations is for #38.
* **The layers mostly slide off one another.** With three layers, only the force-based methods, VBD (StVK) and VBD wind them round the sphere together (713° to 1001°); the bottom layer of XPBD, PD and ESIC stays on the sphere while the upper ones slide off it, and their corners hardly move.
* **All the cloth gets through the funnel**, with every method, now that nothing holds it.

## What comes next

The rest of 0.5 ([[Roadmap]]): predictive contacts (#34), untangling (#37), friction inside the solvers' iterations for PBD and SBD (#38) and incremental potential contact (#66); the browser's methods get the collision pass and the impact zones after the C++ app.

_Last modified: 22 December 2026_
