# OpenCloth

OpenCloth is a collection of OpenGL cloth simulation demos. Each method is implemented as simply as possible, in a single source file, so that learners can see exactly what it takes to get a cloth simulation running. It is meant to be read, run and then re-implemented in your own engine or on another platform or graphics API.

OpenCloth began (0.1) as one program per method; those demos stayed in `v0.1_demos/` until 0.4 and are in the [`v0.4` tag](https://github.com/mmmovania/opencloth/tree/v0.4/v0.1_demos). The WebGL demos are in `web/`. Since 0.2 the code they shared (the cloth data, the explicit Euler, Verlet, implicit Euler and PBD solvers, picking, the ground and ellipsoid colliders and fixed time stepping) is also in a small library without OpenGL, `core/`, with tests: see [[Core Library]]. It is the base for the methods still to come (see the [[Roadmap]]).

Since 0.3 the core also has the collision pipeline every solver shares: contacts, a refitted BVH and a spatial hash, continuous collision detection with self-collision that holds stacks of cloth, and triangle meshes and signed distance fields as obstacles; see [[Collision]].

See the **[[Gallery]]** for pictures of what is on offer.

<img width="260" alt="A falling ribbon coiled into a pile" src="images/self-collision-ribbon-pile.jpg" /> <img width="260" alt="Cloth wound round a spinning sphere" src="images/self-collision-spinning-sphere.jpg" /> <img width="260" alt="Ten sheets stacked over a sphere" src="images/self-collision-ten-sheets.jpg" />

The **[[OpenCloth App]]** shows the core's methods in one window, where you can switch between them, change their parameters while they run and compare their timings. The **[demos on the core](https://github.com/mmmovania/opencloth/tree/master/demos)** (`demos/`) show the same methods one at a time, each in one short file.

## Methods

All demos simulate the same kind of mass-spring (or FEM) cloth pinned at two corners, with an ellipsoid and a floor to collide with. The table names the 0.1 demos, in the `v0.4` tag, and where each method is now (`demos/`, the apps); the WebGL demos are in `web/`.

| Demo | Method |
|---|---|
| OpenCloth_ExplicitEuler (`demos/explicit_euler`) | Explicit (forward) Euler integration, with the midpoint and RK4 options in both apps — see [[Explicit Euler]] |
| OpenCloth_ExplicitEuler_TextureMapped_Lit | Explicit Euler with texture mapping and lighting |
| OpenCloth_ExplicitEuler_Wind (`demos/wind`) | Explicit Euler with a wind force; since 0.4 a force on every triangle, with gusts, for every method — see [[Wind]] |
| OpenCloth_SemiImplicit (`demos/semi_implicit_euler`) | Semi-implicit (symplectic) Euler; also in both apps — see [[Semi-Implicit Euler]] |
| OpenCloth_Verlet (`demos/verlet`) | Position Verlet integration with positions-only strain limiting; also in both apps — see [[Verlet and PBD]] |
| OpenCloth_ImplicitEuler (`demos/implicit_euler`) | Implicit Euler (Baraff & Witkin) solved with conjugate gradients; also in both apps — see [[Implicit Euler]] |
| OpenCloth_IMEX (`demos/imex`) | Implicit-explicit integration (Desbrun et al.); also in both apps — see [[IMEX Integration]] |
| OpenCloth_PositionBasedDynamics (`demos/pbd`) | Position based dynamics (Müller et al.); also in both apps — see [[Verlet and PBD]] |
| OpenCloth_PBD_SelfCollision | Position based dynamics with self-collision and spatial hashing — see [[PBD Self-Collision]] |
| OpenCloth_PBD_SelfCollision_CCD | Position based dynamics with self-collision by continuous collision detection; hanging cloth, ribbon around a turning cylinder, cloth on a rotating sphere and falling ribbon scenes — see [[PBD Self-Collision with CCD]] |
| OpenCloth_CoRotated_Linear_FEM (`demos/corotated_fem`) | Co-rotated linear FEM with plasticity; for cloth triangles too, and in both apps — see [[Corotated FEM]] |
| OpenCloth_MeshlessFEM (`demos/meshless_fem`) | Meshless FEM (Müller et al. 2004): a block of points (phyxels) with no mesh; also in both apps, for the soft body — see [[Meshless FEM]] |
| OpenCloth_Demo_meshless_cloth (`demos/meshless_cloth`) | Meshless cloth (Yuan et al. 2009): the cloth a Kirchhoff-Love thin shell interpolated by radial basis functions in its (u, v) plane, no springs and no triangles; also in both apps (method 15) — see [[Meshless Cloth]] |
| OpenCloth_Verlet_GLSL(GPGPU) | Verlet integration on the GPU with GLSL — see [[Verlet Integration on the GPU]] |
| OpenCloth_Verlet_CUDA_GLSL_OPENCL_CPU | The same Verlet cloth on CPU, GLSL, CUDA and OpenCL, switchable at run time |
| OpenCloth_PBD_GLSL(GPGPU) (`demos/pbd_glsl`) | Position-based Verlet in GLSL fragment shaders after Simon Green, "Stupid OpenGL Shader Tricks" (GDC 2003); also GPU PBD in both apps — see [[Position-Based Cloth on the GPU]] |
| OpenCloth_MassSpring_Verlet_GLSL(GPGPU) (`demos/spring_verlet_glsl`) | Mass-spring cloth and position Verlet in GLSL fragment shaders, after OpenCloth_Verlet_GLSL(GPGPU); also GPU Mass Spring Verlet in both apps — see [[Verlet Integration on the GPU]] |
| `demos/self_collision` | Position based dynamics with self-collision by CCD, on the core: falling ribbon, spinning sphere, ten sheets, cloth on cloth, twisting ribbon, ribbon between two cylinders, ribbon sling, a table (triangle mesh), a torus (distance field); also "PBD + self-collision" in both apps and `web/WebGLOpenClothSelfCollision.html` — see [[Collision]], [[PBD Self-Collision with CCD]] and the [[Gallery]] |
| `demos/xpbd` | XPBD (Macklin et al. 2016, 2019): the springs as compliant constraints, also in both apps — see [[XPBD]] |
| `demos/sbd` | Strain based dynamics (Müller et al. 2014; Game Engine Gems 3): the strain tensor's stretch, shear and area as PBD constraints, each with its own stiffness, also in both apps — see [[Strain Based Dynamics]] |
| `demos/vbd` | Vertex block descent (Chen et al. 2024): implicit Euler's step as an energy minimum, a Newton step per particle, the particles coloured to be independent, on springs or StVK triangles; also in both apps — see [[Vertex Block Descent]] |
| `demos/avbd` | Augmented vertex block descent (Giles et al. 2025): hard constraints by an augmented Lagrangian, an inextensible cloth, hard contacts with Coulomb friction; also in both apps — see [[Augmented Vertex Block Descent]] |
| `demos/pd` | Projective dynamics (Liu et al. 2013, Bouaziz et al. 2014): local projections and a global solve with one prefactored matrix, on springs or strain constraints; also in both apps — see [[Projective Dynamics]] |
| `demos/esic` | Efficient simulation of inextensible cloth (Goldenthal et al. 2007): the warp and weft as constraints, held within 0.1 % by fast projection; also in both apps — see [[Efficient Simulation of Inextensible Cloth]] |
| IPC in both apps (`opencloth/ipc.h`) | Incremental potential contact (Li et al. 2020; C-IPC 2021): a barrier on every contact and a line search that never lets the cloth pass through itself, with friction — see [[Incremental Potential Contact]] |
| OpenCloth_ImplicitEuler_GLSL(GPGPU) (`demos/implicit_glsl`) | Implicit Euler and conjugate gradients in GLSL fragment shaders, after Rodriguez-Navarro and Susin (VRIPHYS 2006); also GPU Implicit Euler in both apps — see [[Implicit Euler on the GPU]] |
| OpenCloth_CorotatedFEM_GLSL(GPGPU) (`demos/implicit_glsl`) | Corotated linear FEM cloth (Etzmuss et al. 2003) in GLSL fragment shaders, on the GPU implicit Euler of Rodriguez-Navarro and Susin (VRIPHYS 2006), each triangle's rotation once a step; also GPU Corotated FEM in both apps — see [[Corotated FEM on the GPU]] |
| OpenCloth_CorotatedFEMTets_GLSL(GPGPU) (`demos/fem_tets_glsl`) | Corotated linear FEM on the 0.1 demo's beam's tetrahedra (Müller et al. 2002) in GLSL fragment shaders: the particles and tetrahedra a texel each, each particle's tetrahedra in an index texture, GPU Implicit Euler's conjugate gradients; also GPU Corotated FEM on the soft body in both apps — see [[Corotated FEM on the GPU]] |
| OpenCloth_MeshlessFEM_GLSL(GPGPU) (`demos/meshless_glsl`) | Meshless FEM (Müller et al. 2004) in GLSL fragment shaders on the 0.1 demo's block: the phyxels a texel each, their neighbours in index textures; also GPU Meshless FEM in both apps — see [[Meshless FEM on the GPU]] |
| OpenCloth_ExplicitEuler_GLSL(GPGPU), OpenCloth_SemiImplicit_GLSL(GPGPU), OpenCloth_Midpoint_GLSL(GPGPU), OpenCloth_RK4_GLSL(GPGPU) (`demos/explicit_glsl`) | The mass-spring cloth with explicit Euler, semi-implicit Euler, midpoint and RK4 in GLSL fragment shaders, the 0.1 demos on the GPU; also GPU Explicit Euler, GPU Semi-implicit Euler, GPU Midpoint and GPU RK4 in both apps — see [[Explicit Euler on the GPU]] |
| OpenCloth_IMEX_GLSL(GPGPU) (`demos/imex_glsl`) | Implicit-explicit integration (Desbrun et al. 1999) in GLSL fragment shaders, the filter by conjugate gradients; also GPU IMEX in both apps — see [[IMEX on the GPU]] |
| OpenCloth_PD_GLSL(GPGPU) (`demos/pd_glsl`) | Projective dynamics (Bouaziz et al. 2014) in GLSL fragment shaders, each iteration the local projections and one Jacobi sweep of the global step, with Chebyshev acceleration (Wang 2015); also GPU PD in both apps — see [[Projective Dynamics on the GPU]] |
| OpenCloth_SBD_GLSL(GPGPU) (`demos/sbd_glsl`) | Strain based dynamics (Müller et al. 2014) on the grid's triangles in GLSL fragment shaders, 8 groups of triangles and 6 of bending triples a pass each, or Jacobi; also GPU SBD in both apps — see [[SBD on the GPU]] |
| OpenCloth_VBD_GLSL(GPGPU) (`demos/vbd_glsl`) | Vertex block descent (Chen et al. 2024) in GLSL fragment shaders, the particles in five colours (i + 2j mod 5), one pass a colour, each particle a Newton step on its 3 × 3 block; also GPU VBD in both apps — see [[VBD on the GPU]] |
| OpenCloth_AVBD_GLSL(GPGPU) (`demos/vbd_glsl`) | Augmented vertex block descent (Giles et al. 2025) in GLSL fragment shaders: GPU VBD with hard (inextensible) springs and hard contacts with the friction cone, each constraint's penalty and multiplier in textures; also GPU AVBD in both apps — see [[AVBD on the GPU]] |
| OpenCloth_XPBD_GLSL(GPGPU) (`demos/xpbd_glsl`) | Extended position based dynamics (Macklin et al. 2016) on the grid's springs in GLSL fragment shaders, 12 groups of springs that share no particle a pass each, or Jacobi; also GPU XPBD in both apps — see [[XPBD on the GPU]] |
| WebGL (`web/`) | mass-spring cloth in the browser with three.js r187 (ES modules: `cloth.js` simulation, `app.js` scene and mouse dragging), plain and textured; GPU PBD, GPU Mass Spring Verlet, GPU Implicit Euler, GPU Explicit Euler, GPU Semi-implicit Euler, GPU Midpoint, GPU RK4, GPU IMEX, GPU XPBD, GPU SBD and GPU PD in GLSL fragment shaders (`WebGLOpenClothGPU.html`, `WebGLOpenClothGPUMassSpring.html`, `WebGLOpenClothGPUImplicit.html`, `WebGLOpenClothGPUExplicit.html`, `WebGLOpenClothGPUSemiImplicit.html`, `WebGLOpenClothGPUMidpoint.html`, `WebGLOpenClothGPURK4.html`, `WebGLOpenClothGPUIMEX.html`, `WebGLOpenClothGPUXPBD.html`, `WebGLOpenClothGPUSBD.html`, `WebGLOpenClothGPUPD.html`); and the [[OpenCloth App]] in WebGL (`WebGLOpenClothApp.html`) |

## Pages

* [[Gallery]]: pictures of the app, the self-collision scenes and the GPU methods
* [[Building and Running]]: download, build with Visual Studio or CMake, controls
* [[OpenCloth App]]: every core method in one window, with parameter sliders and timing plots
* [[Solver Comparison]]: every CPU method on the same scenes: cost, accuracy against a reference, stretch and resolution
* [[Contact Benchmarks]]: five standard contact scenes (drape, rotating sphere, twist, funnel, layers) for every method: crossings, cost, friction
* [[Core Library]]: the shared code without OpenGL, its solvers and its tests
* [[Units and Time Stepping]]: the physical units, the fixed time step and why explicit methods need substeps
* [[Strain Limiting]]: Provot's dynamic inverse on the CPU and on the GPU
* [[Verlet and PBD]]: how Verlet integration and position based dynamics differ
* [[Verlet Integration on the GPU]]: the GLSL ping-pong approach and the CUDA/OpenCL kernels
* [[Position-Based Cloth on the GPU]]: the GDC 2003 fragment-shader cloth (Green, after Jakobsen), in C++ and in the browser
* [[Implicit Euler on the GPU]]: backward Euler with conjugate gradients in fragment shaders (Rodriguez-Navarro and Susin, VRIPHYS 2006)
* [[IMEX Integration]]: the Desbrun et al. method as implemented here
* [[Adding Wind and Collision]]: external forces and the ellipsoid collision
* [[PBD Self-Collision]]: keeping the cloth from passing through itself, and the tangling limitation
* [[Collision]]: the collision pipeline of the core: contacts, broad phase, CCD, self-collision and stacking, rigid impact zones, predictive contacts, untangling, meshes and distance fields
* [[Incremental Potential Contact]]: IPC and C-IPC, contact without intersections by construction, the reference for the contact benchmarks
* [[PBD Self-Collision with CCD]]: continuous collision detection, so the cloth can never pass through itself
  * [[CCD Code Walkthrough]]: the CCD code explained step by step, with links to the source lines
* [[Release History]]: what changed in each release
* [[Roadmap]]: the plan to 1.0: a core library, collision infrastructure and current solvers

## Live WebGL demos

* [The OpenCloth app in WebGL](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothApp.html): every core method in the browser
* [Live WebGL Demo 1](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenCloth.html)
* [Live WebGL Demo 2](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothTextured.html)
* [GPU PBD (GLSL)](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPU.html): position-based cloth simulated in fragment shaders (Green, GDC 2003)
* [GPU Mass Spring Verlet (GLSL)](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUMassSpring.html): mass-spring cloth simulated in fragment shaders
* [GPU Implicit Euler (GLSL)](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUImplicit.html): implicit Euler and conjugate gradients in fragment shaders (Rodriguez-Navarro and Susin, VRIPHYS 2006)
* [PBD with self-collision](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothSelfCollision.html): the eight self-collision scenes; the cloth never passes through itself

## Publications using OpenCloth

* M. Vo, S. G. Narasimhan, and Y. Sheikh, [Texture Illumination Separation for Single-shot Structured Light Reconstruction](http://ieeexplore.ieee.org/xpl/articleDetails.jsp?arnumber=7121014), IEEE Transactions on Pattern Analysis and Machine Intelligence (PAMI), June 2015.
* M. Vo, S. G. Narasimhan, and Y. Sheikh, [Separating Texture and Illumination for Single-Shot Structured Light Reconstruction](https://www.cs.cmu.edu/~ILIM/projects/IL/TextIllumSep/papers/CCD14.pdf), CVPR Workshops, June 2014.
* Hanwen Li and Yi Wan, [An object-oriented system for dynamics-based 3D cloth simulation](http://ieeexplore.ieee.org/xpl/login.jsp?tp=&arnumber=6221705), IEEE ICIST, March 2012.
* Stephen Spinks, [Mass Spring Particle Systems](http://www.stephenspinks.com/project.html), BSc (Hons.) Final Year Report, University of Glamorgan, May 2012.

If OpenCloth has helped your research or project, please let us know by opening an issue on GitHub; we would like to hear how it helped.

_Last modified: 26 December 2026_
