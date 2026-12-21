The contact benchmark scenes (#64) are five standard scenes from the cloth collision literature, the same for every method, so that their contact handling can be compared before 0.5 changes it. They are in the core (`opencloth/contact_scenes.h`), in the C++ app's **scene** menu for every CPU method (the GPU methods and meshless FEM run the 0.1 scene only), and in the browser as scenes 11 to 15 of the [self-collision page](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html?scene=11), stepped there by its PBD with self-collision. `bench_solvers` runs them all as its part E:

```
cmake -S core -B build-core -DOPENCLOTH_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-core --config Release --target bench_solvers
build-core/bench_solvers --part E --csv out           # over an hour, 25 minutes of it ESIC's twist
build-core/bench_solvers --part E --scene 3 --method VBD   # one scene, the methods named VBD...
OpenCloth_App --scene 2 --method 9                     # scene 2 with XPBD in the app
```

## The scenes

| Scene | What happens | What it tests |
|---|---|---|
| 1 Drape on a sphere | A 2 m cloth falls flat onto a sphere of 0.5 m radius whose centre is 1 m above the ground, and settles round it in folds; friction 0.3; 5 s | contact with a curved obstacle, folds |
| 2 Cloth on a rotating sphere | A 3 m cloth falls onto a sphere of 0.35 m radius resting on the ground, which spins up to 3 rad/s about the vertical over a second from 1 s; friction 0.8 with the sphere and the ground; 8 s (the sphere turns 1117°) | friction with a moving surface against friction with the ground (Bridson, Fedkiw and Anderson 2002, figure 2) |
| 3 Twisted cloth | A ribbon 1 m long and 25 cm wide (40 × 10 quads), held at its ends, which turn opposite ways about its length where they are, half a turn each in 8 s (a full turn between them); the ribbon narrows in the middle and folds onto itself | self-contact under twist (Selle, Su, Irving and Fedkiw 2009 twist a cloth with a rotating cylinder) |
| 4 Cloth through a funnel | A 1 m cloth falls into a funnel, an open cone 1.6 m across at the top with a 50 cm neck (a triangle mesh collider), and is pulled down through the neck by its middle particle at 0.3 m/s, from 2 m to 0.35 m; friction 0.1; 7 s | many layers squeezed together, a thin wall caught on the way (Harmon, Vouga, Tamstorf and Grinspun 2008 shove cloth through a narrow funnel) |
| 5 Layers on a rotating sphere | Three 2 m cloths, each turned 15° from the one below and 6 cm above it, fall onto scene 2's sphere, which spins up after 1.5 s; friction 0.8; 8 s (the sphere turns 1031°) | cloth resting on cloth: three times the particles, the layers' contacts carrying the drag, the bottom layer pressed against the obstacles |

![The five scenes with VBD in the app: the drape, the cloth on the rotating sphere, the twisted ribbon, the cloth going through the funnel, the three layers (the top one yellow, the middle one blue)](images/contact-scenes.jpg)

![Scene 5 on the self-collision page after 5 s: the three layers, red, blue and yellow, wound round the spinning sphere together](images/contact-layers.jpg)

The cloth is 200 g/m², 20 quads per side (the apps' default), and keeps 2 cm off the sphere and the funnel. It is softer than the 0.1 demos' cloth: every method's bending is scaled by 0.001 and its shear springs by 0.01 (`ContactScene::Soften`; the app's sliders keep their values). The demos' bending springs are as stiff as their stretch springs (600 against 500 N/m), and on these smaller, lighter cloths they stood like rubber sheets: the drape's cloth balanced on the sphere like a board. At a tenth of the softening it still slid off to one side; at this one it drapes round it. In the app the layers are drawn red, blue and yellow, so that one through another shows. Every method runs as the app runs it, with the app's defaults, and with self-collision where the app has it (thickness 1 cm, 2 passes, the fail-safe after them); the others have the obstacles only. The held particles of the ribbon and the funnel are moved within each substep (`ContactScene::HoldAt`) by the methods with self-collision, so that its continuous collision detection sees their motion: moved all at once at the start of a frame, a held edge could cross the cloth unseen, and a held particle the fail-safe put back would then jump.

The numbers below are from one run on a 2-core cloud machine (double precision, GCC, Release).

## Crossings

The edge–triangle pairs of the cloth that cross each other (`CountIntersections`), the most at any frame, and at the end in brackets where that is fewer; and the particles the self-collision's fail-safe put back at their start, summed over every substep of the run.

| Method | Self-collision | Drape | Rotating sphere | Twist | Funnel | Layers | Put back by the fail-safe |
|---|---|---|---|---|---|---|---|
| explicit Euler | no | 0 | 2629 (2557) | 224 (192) | 1454 (1063) | 5216 (5197) | 0 |
| midpoint (RK2) | no | 0 | 2305 (2011) | 230 (192) | 1383 (1324) | 4673 (4253) | 0 |
| Runge-Kutta (RK4) | no | 0 | 3138 (3098) | 230 (192) | 1146 (869) | 5161 | 0 |
| semi-implicit Euler | no | 0 | 2232 (2202) | 232 (196) | 1262 (956) | 5022 (4647) | 0 |
| Verlet | no | 11 (9) | 2338 (2323) | 226 (192) | 1154 (946) | 5035 (4791) | 0 |
| implicit Euler | no | 22 (0) | 38 | 224 (136) | 1172 (475) | 5805 (5726) | 0 |
| IMEX | no | 33 (0) | 1327 | blew up | 740 (334) | 3590 (3373) | 0 |
| corotated FEM | no | 283 (65) | 0 | 413 (405) | 1272 (491) | 3567 (2872) | 0 |
| PBD | yes | 0 | 0 | 0 | 0 | 0 | 20 (drape), 100 (rotating sphere), 8778 (twist), 268 (funnel), 767 (layers) |
| XPBD | yes | 0 | 0 | 0 | 0 | 0 | 0 |
| SBD | no | 482 (0) | 8433 (8413) | 488 (45) | 39011 (34564) | 12052 (3305) | 0 |
| VBD | yes | 0 | 0 | 0 | 0 | 0 | 706 (layers) |
| VBD (StVK) | yes | 0 | 0 | 0 | 0 | 0 | 722 (twist), 4226 (funnel) |
| AVBD | yes | 0 | 0 | 0 | 0 | 0 | 0 |
| PD | yes | 0 | 0 | 0 | 0 | 0 | 0 |
| PD (strain) | yes | 0 | 0 | 0 | 0 | 0 | 0 |
| ESIC | yes | 0 | 0 | 0 | 0 | 0 | 271 (twist) |

* **Every method with self-collision kept the cloth free of crossings at every frame of every scene.** The fail-safe was needed by PBD in every scene (one substep a frame: 20 particles put back over the drape's run, 100, 8778 in the twist, 268, 767), by VBD (StVK) in the twist and the funnel (722 and 4226), by VBD in the layers (706) and by ESIC in the twist (271).
* **Without self-collision the soft cloth passes through itself in every scene**: in the drape up to 283 crossings during the run (482 for SBD); on the rotating sphere 2011 to 3098 at the end for the explicit methods (8413 for SBD), where implicit Euler's ended with 38 and corotated FEM's with none; in the twist 136 to 405 (45 for SBD); in the funnel 334 to 1324 (34564 for SBD); and in the layers, which fall through each other, 2872 to 5726.

## Time and stretch

The time per 1/60 s frame and the largest stretch of a warp or weft edge at the end.

| Method | Drape | Rotating sphere | Twist | Funnel | Layers |
|---|---|---|---|---|---|
| explicit Euler | 1.5 ms, 1.6 % | 1.7 ms, 10.1 % | 12.9 ms, 4.0 % | 4.4 ms, 0.9 % | 3.9 ms, 8.7 % |
| midpoint (RK2) | 2.3 ms, 1.4 % | 2.6 ms, 10.1 % | 24.4 ms, 3.9 % | 7.1 ms, 1.0 % | 6.4 ms, 5.1 % |
| Runge-Kutta (RK4) | 4.6 ms, 1.5 % | 5.4 ms, 10.1 % | 49.1 ms, 3.9 % | 12.8 ms, 0.6 % | 12.7 ms, 5.5 % |
| semi-implicit Euler | 0.7 ms, 1.6 % | 0.8 ms, 8.3 % | 3.9 ms, 3.9 % | 1.6 ms, 0.5 % | 2.0 ms, 4.1 % |
| Verlet | 0.7 ms, 1.6 % | 1.0 ms, 8.4 % | 3.9 ms, 3.9 % | 1.7 ms, 0.4 % | 1.8 ms, 4.1 % |
| implicit Euler | 1.6 ms, 5.2 % | 1.4 ms, 10.6 % | 2.1 ms, 4.2 % | 2.0 ms, 0.9 % | 5.0 ms, 10.2 % |
| IMEX | 0.8 ms, 2.4 % | 1.0 ms, 9.1 % | blew up | 0.9 ms, 12.2 % | 2.1 ms, 4.7 % |
| corotated FEM | 2.5 ms, 2.1 % | 2.9 ms, 2.0 % | 4.4 ms, 72.2 % | 3.5 ms, 0.7 % | 8.0 ms, 3.9 % |
| PBD | 2.8 ms, 17.5 % | 2.9 ms, 50.0 % | 17.2 ms, 179.2 % | 8.0 ms, 68.4 % | 26.0 ms, 98.2 % |
| XPBD | 17.1 ms, 1.4 % | 16.9 ms, 4.7 % | 37.8 ms, 14.5 % | 36.6 ms, 2.7 % | 107 ms, 1.8 % |
| SBD | 1.5 ms, 8.9 % | 1.5 ms, 20.6 % | 1.3 ms, 22.4 % | 1.5 ms, 11.3 % | 4.2 ms, 35.8 % |
| VBD | 20.0 ms, 1.1 % | 21.6 ms, 3.5 % | 48.3 ms, 15.3 % | 42.3 ms, 0.8 % | 157 ms, 109.6 % |
| VBD (StVK) | 43.3 ms, 1.7 % | 48.5 ms, 1.2 % | 74.7 ms, 66.6 % | 93.0 ms, 35.4 % | 205 ms, 4.4 % |
| AVBD | 39.6 ms, 0.2 % | 43.9 ms, 0.1 % | 84.6 ms, 8.9 % | 104 ms, 0.3 % | 368 ms, 1.2 % |
| PD | 16.0 ms, 1.2 % | 18.3 ms, 2.4 % | 44.0 ms, 6.9 % | 36.1 ms, 1.9 % | 158 ms, 2.6 % |
| PD (strain) | 27.6 ms, 2.8 % | 19.1 ms, 3.5 % | 45.8 ms, 13.9 % | 45.6 ms, 2.5 % | 147 ms, 5.9 % |
| ESIC | 25.1 ms, 0.1 % | 23.8 ms, 0.3 % | 3059 ms, 62.1 % | 42.3 ms, 0.3 % | 160 ms, 1.3 % |

* **Self-collision costs more than the solvers.** XPBD takes 17 to 38 ms a frame in the first four scenes with self-collision in each of its 10 substeps, against 0.95 ms on the solver comparison's scene without it ([[Solver Comparison]]), and 107 ms with the three layers; PBD, with one substep, 2.9 to 26 ms.
* **The layers made the bounding volume hierarchy slow**, until it learnt to rebuild. It was built once over the three stacked cloths and then only refitted; when XPBD's layers slid apart, its boxes grew to cover most of the scene and every query visited most of the tree: XPBD took 896 ms a frame on average. It is now built again when it has grown 1.5 times looser than when built (`Bvh::Looseness`, the inner nodes' surface area over the leaves'), and XPBD takes 75 ms. It finds the same pairs either way.
* **IMEX blows up on the ribbon.** Its particles weigh 0.125 g, 64 times less than the 0.1 scene's, and IMEX takes the springs' damping explicitly: with the apps' damping it blew up at 8, 32 and 128 substeps; without damping it was stable from 8.
* **ESIC takes 3 s a frame on the twisted ribbon.** Its warp and weft edges cannot stretch, and with the ends turned half a turn apart where they are, an edge from corner to corner would need 3 % more length (√(1 + 0.25²) m): its projection does not converge, so it takes its steps again in halves, and the ribbon still ends 62 % stretched somewhere. This is the one scene that asks the impossible of an inextensible cloth.

## Obstacles, friction and getting through

The deepest any particle went into the ground or a sphere (and in which scenes), how far the cloth's corners turned with the spinning sphere (in the layers, every layer's corners), and how much of the cloth got below the funnel's neck.

| Method | Deepest into the ground or a sphere | Corners turned with the sphere (of 1117°) | Corners turned, layers (of 1031°) | Cloth below the funnel's neck |
|---|---|---|---|---|
| explicit Euler | 0.0 cm | 782° | 906° | 100 % |
| midpoint (RK2) | 0.0 cm | 809° | 906° | 100 % |
| Runge-Kutta (RK4) | 0.1 cm | 769° | 907° | 100 % |
| semi-implicit Euler | 0.2 cm | 667° | 861° | 100 % |
| Verlet | 0.2 cm | 677° | 860° | 100 % |
| implicit Euler | 1.9 cm (rotating sphere, layers) | 8° | 505° | 100 % |
| IMEX | 1.2 cm (rotating sphere) | 350° | 846° | 100 % |
| corotated FEM | 0.0 cm | 6° | 525° | 100 % |
| PBD | 3.9 cm (rotating sphere, funnel, layers) | 261° | 704° | 100 % |
| XPBD | 0.4 cm | 892° | 506° | 100 % |
| SBD | 2.0 cm (rotating sphere) | 756° | 974° | 100 % |
| VBD | 3.7 cm (layers) | 0° | 256° | 100 % |
| VBD (StVK) | 1.2 cm (funnel) | 0° | 270° | 100 % |
| AVBD | 0.1 cm | 0° | 294° | 100 % |
| PD | 0.4 cm | 0° | 357° | 100 % |
| PD (strain) | 0.6 cm | 0° | 2° | 100 % |
| ESIC | 0.6 cm | 0° | 331° | 100 % |


* **The self-collision presses the cloth into the obstacles.** It runs after the obstacles' contacts and pushes folds and layers apart without them: PBD's cloth went up to 3.9 cm into the ground or a sphere, VBD's 3.7 cm under the layers, the other methods' with self-collision up to 1.2 cm. (Implicit Euler's cloth, without self-collision, went 1.9 cm into the sphere under the layers.) This is for #36 and #34.
* **The ground has no friction for PBD, XPBD and SBD.** Their solvers put a particle that sank below the ground back on it (`CollideGround`, without the start position that its friction needs), so it is on the ground, not under it, when the scene's contacts are found, and the ground's Coulomb friction never acts. The spinning sphere drags their cloth round over the ground: in scene 2 their corners turned 261° to 892° of the sphere's 1117°, where VBD's, AVBD's, PD's and ESIC's turned none and implicit Euler's and corotated FEM's 6° to 8°. The explicit methods' cloth, which passes through itself there thousands of times, turned 667° to 809°, and IMEX's 350°. With the layers every method's corners but XPBD's turned further. The cloth's contacts with itself have no friction in the apps' methods yet (the self-collision demo and its page in the browser have it). This is for #38 (friction).
* **All the soft cloth gets through the funnel**, with every method.

## What comes next

These are the "before" numbers for the rest of 0.5 ([[Roadmap]]): rigid impact zones as the fail-safe (#36), predictive contacts (#34), untangling (#37), friction for every method (#38) and incremental potential contact (#66).

_Last modified: 21 December 2026_
