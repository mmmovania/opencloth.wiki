The contact benchmark scenes (#64) are five standard scenes from the cloth collision literature, the same for every method, so that their contact handling can be compared before 0.5 changes it. They are in the core (`opencloth/contact_scenes.h`), in the C++ app's **scene** menu for every CPU method (the GPU methods and meshless FEM run the 0.1 scene only), and in the browser as scenes 11 to 15 of the [self-collision page](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html?scene=11), stepped there by its PBD with self-collision. `bench_solvers` runs them all as its part E:

```
cmake -S core -B build-core -DOPENCLOTH_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-core --config Release --target bench_solvers
build-core/bench_solvers --part E --csv out           # about 20 minutes
build-core/bench_solvers --part E --scene 3 --method VBD   # one scene, the methods named VBD...
OpenCloth_App --scene 2 --method 9                     # scene 2 with XPBD in the app
```

## The scenes

| Scene | What happens | What it tests |
|---|---|---|
| 1 Drape on a sphere | A 2 m cloth falls flat onto a sphere of 0.5 m radius whose centre is 1 m above the ground, and settles round it in folds; friction 0.3; 5 s | contact with a curved obstacle, folds |
| 2 Cloth on a rotating sphere | A 3 m cloth falls onto a sphere of 0.35 m radius resting on the ground, which spins up to 3 rad/s about the vertical over a second from 1 s; friction 0.8 with the sphere and the ground; 8 s (the sphere turns 1117°) | friction with a moving surface against friction with the ground (Bridson, Fedkiw and Anderson 2002, figure 2) |
| 3 Twisted cloth | A ribbon 1 m long and 25 cm wide (40 × 10 quads), held at its ends, which turn opposite ways about its length, half a turn each in 8 s (a full turn between them), while they close from 1 m to 0.6 m; twisted and slack, the ribbon sags and folds onto itself | self-contact under twist (Selle, Su, Irving and Fedkiw 2009 twist a cloth with a rotating cylinder) |
| 4 Cloth through a funnel | A 1 m cloth falls into a funnel, an open cone 1.6 m across at the top with a 50 cm neck (a triangle mesh collider), and is pulled down through the neck by its middle particle at 0.3 m/s, from 2 m to 0.35 m; friction 0.1; 7 s | many layers squeezed together, a thin wall caught on the way (Harmon, Vouga, Tamstorf and Grinspun 2008 shove cloth through a narrow funnel) |
| 5 Layers on a rotating sphere | Three 2 m cloths, each turned 15° from the one below and 6 cm above it, fall onto scene 2's sphere, which spins up after 1.5 s; friction 0.8; 8 s (the sphere turns 1031°) | cloth resting on cloth: three times the particles, the layers' contacts carrying the drag, the bottom layer pressed against the obstacles |

![The first four scenes with XPBD in the app: the drape, the cloth on the rotating sphere, the twisted ribbon at the end, the cloth going through the funnel](images/contact-scenes.jpg)

![Scene 5 on the self-collision page after 5 s: the three layers wound round the spinning sphere together](images/contact-layers.jpg)

The cloth is 200 g/m², 20 quads per side (the apps' default), and keeps 2 cm off the sphere and the funnel. Every method runs as the app runs it, with the app's defaults, and with self-collision where the app has it (thickness 1 cm, 2 passes, the fail-safe after them); the others have the obstacles only. The held particles of the ribbon and the funnel are moved within each substep (`ContactScene::HoldAt`) by the methods with self-collision, so that its continuous collision detection sees their motion: moved all at once at the start of a frame, a held edge could cross the cloth unseen, and a held particle the fail-safe put back would then jump.

The numbers below are from one run on a 2-core cloud machine (double precision, GCC, Release).

## Crossings

The edge–triangle pairs of the cloth that cross each other (`CountIntersections`), the most at any frame, and at the end in brackets where that is fewer; and the particles the self-collision's fail-safe put back at their start, summed over every substep of the run.

| Method | Self-collision | Drape | Rotating sphere | Twist | Funnel | Layers | Put back by the fail-safe |
|---|---|---|---|---|---|---|---|
| explicit Euler | no | 0 | 0 | 30 (20) | 237 (169) | 2610 (688) | 0 |
| midpoint (RK2) | no | 0 | 0 | 30 (20) | 234 (178) | 2354 (1234) | 0 |
| Runge-Kutta (RK4) | no | 0 | 0 | 30 (20) | 241 (177) | 2353 (1246) | 0 |
| semi-implicit Euler | no | 0 | 0 | 30 (20) | 238 (217) | 2647 (1202) | 0 |
| Verlet | no | 0 | 0 | 30 (20) | 239 (217) | 2646 (1158) | 0 |
| implicit Euler | no | 0 | 0 | 30 (22) | 0 | 2108 (945) | 0 |
| IMEX | no | 0 | 0 | blew up | 21 (0) | 2075 (1120) | 0 |
| corotated FEM | no | 0 | 0 | 26 (14) | 20 (0) | 2530 (955) | 0 |
| PBD | yes | 0 | 0 | 0 | 0 | 0 | 193 (funnel), 18 (layers) |
| XPBD | yes | 0 | 0 | 0 | 0 | 0 | 0 |
| SBD | no | 46 (19) | 1 (0) | 72 (26) | 1125 (517) | 2268 (1787) | 0 |
| VBD | yes | 0 | 0 | 0 | 0 | 0 | 0 |
| VBD (StVK) | yes | 0 | 0 | 0 | 0 | 0 | 0 |
| AVBD | yes | 0 | 0 | 0 | 0 | 0 | 0 |
| PD | yes | 0 | 0 | 0 | 0 | 0 | 4 (funnel) |
| PD (strain) | yes | 0 | 0 | 0 | 0 | 0 | 49 (funnel) |
| ESIC | yes | 0 | 0 | 0 | 0 | 0 | 0 |

* **Every method with self-collision kept the cloth free of crossings at every frame of every scene.** The fail-safe was needed only by PBD (one substep a frame: 193 particles put back over the funnel's run, 18 over the layers') and PD in the funnel (4 and 49).
* **Without self-collision the cloth passes through itself**: in the twist (14 to 26 crossings at the end, up to 30 during the run, 72 for SBD), in the funnel (169 to 217 for the explicit methods, 517 for SBD) and above all in the layers, which fall through each other (688 to 1787 at the end, over 2000 during the run). Implicit Euler's cloth went through the funnel without crossing; IMEX's and corotated FEM's crossed (21 and 20) and came undone. At 20 quads the drape and the rotating sphere fold too little for the cloth to touch itself, except SBD's, which stretches 29 % in the drape and crosses itself there (46 crossings at the most, 19 at the end).

## Time and stretch

The time per 1/60 s frame and the largest stretch of a warp or weft edge at the end.

| Method | Drape | Rotating sphere | Twist | Funnel | Layers |
|---|---|---|---|---|---|
| explicit Euler | 1.2 ms, 1.6 % | 1.0 ms, 3.0 % | 19.6 ms, 2.0 % | 11.0 ms, 10.0 % | 3.7 ms, 6.9 % |
| midpoint (RK2) | 2.2 ms, 1.6 % | 1.8 ms, 2.9 % | 34.8 ms, 2.0 % | 14.8 ms, 10.1 % | 6.6 ms, 3.7 % |
| Runge-Kutta (RK4) | 4.4 ms, 1.6 % | 3.5 ms, 2.8 % | 70.9 ms, 2.0 % | 24.0 ms, 10.1 % | 13.1 ms, 4.7 % |
| semi-implicit Euler | 0.6 ms, 1.6 % | 0.6 ms, 2.9 % | 5.3 ms, 2.0 % | 3.8 ms, 10.4 % | 1.8 ms, 2.7 % |
| Verlet | 0.6 ms, 1.6 % | 0.6 ms, 2.9 % | 5.7 ms, 2.0 % | 3.9 ms, 10.6 % | 1.9 ms, 2.7 % |
| implicit Euler | 1.5 ms, 4.2 % | 1.3 ms, 10.9 % | 1.7 ms, 1.8 % | 1.7 ms, 4.3 % | 5.7 ms, 8.0 % |
| IMEX | 0.7 ms, 4.4 % | 0.7 ms, 6.0 % | blew up | 0.9 ms, 5.4 % | 2.0 ms, 9.7 % |
| corotated FEM | 1.7 ms, 3.5 % | 1.7 ms, 6.1 % | 4.5 ms, 1.4 % | 2.6 ms, 3.1 % | 7.0 ms, 5.5 % |
| PBD | 1.6 ms, 20.9 % | 1.6 ms, 35.1 % | 4.0 ms, 29.2 % | 5.7 ms, 44.9 % | 17.5 ms, 93.5 % |
| XPBD | 13.2 ms, 3.1 % | 12.0 ms, 5.5 % | 34.1 ms, 5.9 % | 16.6 ms, 7.4 % | 74.7 ms, 2.9 % |
| SBD | 1.2 ms, 29.4 % | 1.2 ms, 61.5 % | 1.2 ms, 27.5 % | 1.2 ms, 17.0 % | 3.5 ms, 102.3 % |
| VBD | 16.3 ms, 2.4 % | 16.2 ms, 3.2 % | 38.6 ms, 4.9 % | 19.4 ms, 6.5 % | 116.8 ms, 5.3 % |
| VBD (StVK) | 29.9 ms, 1.9 % | 29.6 ms, 2.8 % | 48.9 ms, 4.6 % | 34.0 ms, 13.0 % | 156.2 ms, 4.9 % |
| AVBD | 31.0 ms, 0.6 % | 30.7 ms, 0.4 % | 73.9 ms, 4.4 % | 40.4 ms, 2.2 % | 203.4 ms, 1.2 % |
| PD | 13.4 ms, 4.5 % | 13.6 ms, 3.7 % | 37.9 ms, 3.0 % | 17.9 ms, 5.3 % | 93.4 ms, 5.0 % |
| PD (strain) | 15.5 ms, 3.6 % | 15.8 ms, 4.2 % | 38.6 ms, 2.7 % | 19.9 ms, 4.2 % | 100.9 ms, 7.8 % |
| ESIC | 17.9 ms, 0.3 % | 18.2 ms, 0.7 % | 59.5 ms, 2.6 % | 27.4 ms, 14.1 % | 117.9 ms, 1.2 % |

* **Self-collision costs more than the solvers.** XPBD takes 12 to 34 ms a frame in the first four scenes with self-collision in each of its 10 substeps, against 0.95 ms on the solver comparison's scene without it ([[Solver Comparison]]), and 75 ms with the three layers; PBD, with one substep, 1.6 to 17.5 ms. The twisted ribbon costs XPBD, VBD, AVBD, PD and ESIC 2.4 to 3.3 times what the drape does.
* **The layers made the bounding volume hierarchy slow**, until it learnt to rebuild. It was built once over the three stacked cloths and then only refitted; when XPBD's layers slid apart, its boxes grew to cover most of the scene and every query visited most of the tree: XPBD took 896 ms a frame on average. It is now built again when it has grown 1.5 times looser than when built (`Bvh::Looseness`, the inner nodes' surface area over the leaves'), and XPBD takes 75 ms. It finds the same pairs either way.
* **IMEX blows up on the ribbon.** Its particles weigh 0.125 g, 64 times less than the 0.1 scene's, and IMEX takes the springs' damping explicitly: with the apps' damping it blew up at 8, 32 and 128 substeps; without damping it was stable from 32.

## Obstacles, friction and getting through

The deepest any particle went into the ground or a sphere (and in which scenes), how far the cloth's corners turned with the spinning sphere (in the layers, every layer's corners), and how much of the cloth got below the funnel's neck.

| Method | Deepest into the ground or a sphere | Corners turned with the sphere (of 1117°) | Corners turned, layers (of 1031°) | Cloth below the funnel's neck |
|---|---|---|---|---|
| explicit Euler | 0.0 cm | 1° | 446° | 49 % |
| midpoint (RK2) | 0.0 cm | 1° | 134° | 48 % |
| Runge-Kutta (RK4) | 0.0 cm | 1° | 91° | 48 % |
| semi-implicit Euler | 0.0 cm | 1° | 75° | 50 % |
| Verlet | 0.0 cm | 1° | 75° | 51 % |
| implicit Euler | 1.9 cm (rotating sphere) | 8° | 92° | 100 % |
| IMEX | 0.0 cm | 14° | 608° | 100 % |
| corotated FEM | 0.0 cm | 2° | 54° | 100 % |
| PBD | 4.1 cm (funnel, layers) | 172° | 559° | 100 % |
| XPBD | 0.4 cm (layers) | 665° | 345° | 100 % |
| SBD | 0.0 cm | 215° | 825° | 100 % |
| VBD | 0.5 cm (funnel, layers) | 0° | 40° | 100 % |
| VBD (StVK) | 0.3 cm (layers) | 0° | 95° | 87 % |
| AVBD | 0.1 cm (layers) | 0° | 50° | 100 % |
| PD | 0.4 cm (layers) | 4° | 117° | 100 % |
| PD (strain) | 1.1 cm (layers) | 0° | 82° | 100 % |
| ESIC | 0.5 cm (layers) | 0° | 53° | 83 % |


* **Under the layers the self-collision presses the bottom cloth into the obstacles.** The self-collision runs after the obstacles' contacts and pushes the layers apart without them: PBD's cloth went 4.1 cm into the ground or the sphere under the layers (and 2.4 cm into the ground in the funnel), the others' 0.1 to 1.1 cm. (Implicit Euler's cloth, without self-collision, went 1.9 cm into the sphere in scene 2.) This is for #36 and #34.
* **The ground has no friction for PBD, XPBD and SBD.** Their solvers put a particle that sank below the ground back on it (`CollideGround`, without the start position that its friction needs), so it is on the ground, not under it, when the scene's contacts are found, and the ground's Coulomb friction never acts. The spinning sphere drags their cloth round over the ground: in scene 2, XPBD's corners turned 665° of the sphere's 1117°, SBD's 215° and PBD's 172°, where the other methods' corners turned 0° to 14°. With the layers the corners of every method but XPBD turned further than in scene 2 (40° to 825°). The cloth's contacts with itself have no friction in the apps' methods yet (the self-collision demo and its page in the browser have it). This is for #38 (friction).
* **The methods without self-collision get only half their cloth through the funnel**: the explicit methods' cloth passes through itself (169 to 217 crossings at the end), and half of it is still above the neck. ESIC's and VBD (StVK)'s got 83 % and 87 % through.

## What comes next

These are the "before" numbers for the rest of 0.5 ([[Roadmap]]): rigid impact zones as the fail-safe (#36), predictive contacts (#34), untangling (#37), friction for every method (#38) and incremental potential contact (#66).

_Last modified: 21 December 2026_
