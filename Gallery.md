# Gallery

What OpenCloth does, in pictures. Every picture is a program in the repository you can run; the web ones also [live in the browser](#in-the-browser).

## The OpenCloth app

![The OpenCloth app: PBD with self-collision, with its panel and the timing plots](images/app-self-collision.jpg)

The [[OpenCloth App]] (`app/`): every core method in one window. Here "PBD + self-collision" (since 0.5: PBD with the Collision panel), with its panel (thickness, resolve passes, broad phase, the BVH) and the timing plots that compare the methods.

![The OpenCloth app in WebGL, with the BVH over the triangles shown](images/web-app.jpg)

The same app in the browser ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html)), the boxes of one level of the BVH over the cloth's triangles drawn over it.

## Self-collision

`demos/self_collision` (keys 1 to 8, B shows the BVH): position based dynamics with continuous collision detection, so the cloth never passes through itself. See [[PBD Self-Collision with CCD]].

| | | |
|:---:|:---:|:---:|
| ![A falling ribbon coiled into a pile](images/self-collision-ribbon-pile.jpg) | ![Cloth wound round a spinning sphere](images/self-collision-spinning-sphere.jpg) | ![Ten sheets stacked over a sphere](images/self-collision-ten-sheets.jpg) |
| **1. Falling ribbon:** 8 m of ribbon let go in a loose helix coils into a pile | **2. Spinning sphere:** the ground holds the border, the sphere's friction winds the middle into spiral folds | **3. Ten sheets:** each turned 9° from the last, stacked over a sphere and the ground |
| ![A small cloth resting on a sheet held at its corners](images/self-collision-cloth-on-cloth.jpg) | ![A ribbon twisted from its lower end](images/self-collision-twisting-ribbon.jpg) | ![A ribbon braided between two turning cylinders](images/self-collision-two-cylinders.jpg) |
| **4. Cloth on cloth:** a small cloth falls onto a sheet held at its corners | **5. Twisting ribbon:** both ends held in place, the bottom turned round and round | **6. Two cylinders:** turning opposite ways, they braid the ribbon held between them |
| ![A cylinder winding up a ribbon sling](images/self-collision-sling.jpg) | | |
| **7. Ribbon sling:** a cylinder drops into a ribbon hanging as a U, then winds it up like a swing | | |

![The self-collision scenes in the browser: ten sheets](images/web-self-collision.jpg)

The same eight scenes in the browser ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html)), on the web app's port of the core's collision code.

## The demos on the core and the GPU methods

| | |
|:---:|:---:|
| ![PBD cloth over the ellipsoid](images/demo-pbd.jpg) | ![Implicit Euler in GLSL fragment shaders, dragged over the ellipsoid](images/gpu-implicit-euler.png) |
| **`demos/pbd`:** one method, a window and the solver's step, to read and learn from | **GPU Implicit Euler:** backward Euler and conjugate gradients in fragment shaders; see [[Implicit Euler on the GPU]] |

## The solvers of 0.45

| | |
|:---:|:---:|
| ![XPBD on the springs of the mass-spring methods, and the soft body](images/xpbd.jpg) | ![The same cloth with SBD, every mode stiff and the weft soft](images/sbd.jpg) |
| **XPBD:** the springs as constraints with their real stiffness; see [[XPBD]] | **Strain based dynamics:** a soft weft stretches down to the ground, the warp holds; see [[Strain Based Dynamics]] |
| ![VBD: each particle's colour, and StVK triangles on the torus](images/vbd.jpg) | ![PD: the cloth on the springs, and on strain constraints on the torus](images/pd.jpg) |
| **Vertex block descent:** each particle in its colour, and a cloth of StVK triangles on the torus; see [[Vertex Block Descent]] | **Projective dynamics:** the cloth on the springs, and on strain constraints on the torus; see [[Projective Dynamics]] |
| ![AVBD: an inextensible cloth on the ellipsoid and on the torus](images/avbd.jpg) | ![ESIC: the cloth within 0.1 % strain, and its warp and weft coloured by force](images/esic.jpg) |
| **Augmented vertex block descent:** an inextensible cloth, its springs hard constraints; see [[Augmented Vertex Block Descent]] | **Inextensible cloth by fast projection:** the warp and weft within 0.1 %, and the forces that hold them; see [[Efficient Simulation of Inextensible Cloth]] |

## In the browser

* [The OpenCloth app](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html)
* [PBD with self-collision: the eight scenes](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html)
* [GPU PBD](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPU.html), [GPU Mass Spring Verlet](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUMassSpring.html), [GPU Implicit Euler](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUImplicit.html)

_Last modified: 20 December 2026_
