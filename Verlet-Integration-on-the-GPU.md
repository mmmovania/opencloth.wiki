Verlet integration maps well to the GPU: every particle can be updated independently from the positions of the previous step. Two demos show this:

* **OpenCloth_Verlet_GLSL(GPGPU)** runs the cloth in GLSL fragment shaders, and can switch to the CPU for comparison.
* **OpenCloth_Verlet_CUDA_GLSL_OPENCL_CPU** runs the same 64×64 cloth on the CPU (plain and optimized), in GLSL, in CUDA and in OpenCL. Press space to switch mode.

For position-based cloth on the GPU (constraints instead of springs, after Simon Green's GDC 2003 talk), see [[Position-Based Cloth on the GPU]].

The GLSL implementation follows the point-centric approach described by [Georgii et al.](http://wwwcg.in.tum.de/Research/data/Publications/simpra05.pdf). The paper also describes an edge-centric variant, which OpenCloth does not use.

## Data layout and ping-pong

Each particle is one texel (GLSL) or one array element (CUDA, OpenCL) holding its position. Verlet needs the previous position too, so there are two arrays: `X` (current) and `X_last` (previous).

A pass cannot read and write the same buffer, so there are two copies of the pair, indexed by `readID` and `writeID`. Each pass reads `X[readID]` and `X_last[readID]`, writes `X[writeID]` and `X_last[writeID]`, and then swaps the two indices. In GLSL the two pairs are the colour attachments of two framebuffer objects, written with multiple render targets (`glDrawBuffers(2, mrt)`). A pass draws a full screen quad so that the fragment shader runs once per particle.

```cpp
void GPGPUPass(GLSLShader& shader) {
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fboID[writeID]);
    glDrawBuffers(2, mrt);
    // bind X[readID] to unit 0 and X_last[readID] to unit 1
    shader.Use();
        DrawFullScreenQuad();
    shader.UnUse();
    std::swap(readID, writeID);
}
```

## The Verlet pass

Per particle (`shaders/verlet.fs`, `verlet_kernel.cu`, `verlet_kernel.cl`):

```
x      = X[i];   x_last = X_last[i]
v      = (x - x_last) / dt
m      = mass of an interior particle, halved on an edge (a quarter at a corner)
F      = (gravity + damping * v) * m
for each of the 12 neighbours (4 structural, 4 shear, 4 bend):
    F += spring force (Hooke + damping along the spring)
a      = F / m                          (0 for the two pinned corners)
x_new  = 2x - x_last + a·dt²
collide with the ellipsoid and the floor
X[i] = x_new;   X_last[i] = x
```

The constants (spring stiffness and damping, gravity, mass, damping, the substep dt and the ellipsoid matrices) are set once in `main.cpp`. The GLSL shader receives them as uniforms. The CUDA kernel receives them as one `ClothParams` struct passed by value (see `cloth_params.h`). The OpenCL kernel receives them as kernel arguments. Before release 0.1, each backend had its own hard-coded copy, and the copies had drifted apart.

## Time stepping

Each frame takes as many fixed 1/60 s steps as the elapsed time requires (see [[Units and Time Stepping]]). Every step is 48 substeps, and each substep is:

1. one Verlet pass
2. two [[Strain Limiting]] passes (`shaders/strain.fs`, the `strainLimit` kernels)

That is 144 passes or kernel launches per 1/60 s. The particles of the 64×64 grid weigh less than a gram (see [[Units and Time Stepping]]), so Verlet needs these small steps. This costs little on the GPU, and it lets every mode run at the same real-time speed regardless of frame rate.

## Getting the positions to the screen

* **GLSL:** the final positions are copied into the vertex buffer with a pixel buffer readback (`glReadPixels` into `GL_PIXEL_PACK_BUFFER`).
* **CUDA:** the vertex buffer is registered with CUDA (`cudaGraphicsGLRegisterBuffer`). The kernels write the positions straight into it while it is mapped.
* **OpenCL:** the kernel writes to an OpenCL buffer that is read back into the mapped vertex buffer.

## Dragging points

To pick a point, its position is read from the vertex buffer. The buffer must be bound before `glMapBuffer`; mapping with nothing bound returns NULL. Dragging writes the new position into both the current and the previous position, so the point has zero velocity. In GLSL this is `glTexSubImage2D` into the two textures. In CUDA and OpenCL, `SetPointCUDA` and `SetPointOpenCL` write into the buffers that the next launch reads.

## In the apps: GPU Mass Spring Verlet

The same cloth, rewritten on the core for the [[OpenCloth App]], its shaders written once in `shaders/` for both apps, (both the C++ and the web app, method **GPU Mass Spring Verlet (GLSL)**), the C++ demo `demos/spring_verlet_glsl` (`OpenCloth_MassSpring_Verlet_GLSL(GPGPU)`; `OpenCloth_MassSpring_Verlet_GLSL_GPGPU` with CMake) and the page `web/WebGLOpenClothGPUMassSpring.html` ([live](https://raw.githack.com/mmmovania/opencloth/master/web/WebGLOpenClothGPUMassSpring.html)). The C++ app and demo share `demos/common/gpu_cloth.h` (OpenGL 3.3) with GPU PBD; the web has `web/app/gpu_method.js` (three.js, GLSL ES 3.0). It keeps the 0.1 demo's structure, with the app's scene, units and defaults:

* The positions and the previous positions are two textures of one render target (multiple render targets), ping-pong between two such targets; a second texture holds whether each particle is pinned, and its mass.
* **Pass 1, forces and Verlet**, as `verlet.fs` (`shaders/mass_spring/verlet.frag`): gravity, air drag per kilogram and the 12 springs to the structural, shear and bending neighbours on the grid (`ks` and `kd` as `opencloth::ComputeForces`), and the mouse spring; then `x' = 2x − x_prev + f/m·h²`. A pinned particle stays, or follows the mouse. The force is `shaders/mass_spring/forces.glsl`, which the other GPU mass-spring methods share (#77); Verlet gives it the velocity `(x − x_prev)/h`.
* **Pass 2, strain limiting and contact**, as `strain.fs`: the structural and shear springs longer than 110 % of their rest length are shortened (the mean correction, with x_prev moved too, so the velocity stays); then the ground and the ellipsoid push the particle out, and its velocity loses the part into the surface and, with "slide", the contact friction of the rest.
* A normals pass, and the vertex shader draws the cloth from the textures.

The defaults are the Verlet method's: 24 substeps, kd −0.25 N s/m, air drag −1.25 /s, with **auto substeps** raising them when the cloth needs more (see *Stable steps* on [[OpenCloth App]]). `opencloth::GridSpringVerlet` (and `GridSpringVerlet` in `web/app/core.js`) computes the same on the CPU; both stability tests run it. `--check N` in the C++ demo and `check()` in the browser compare the GPU with it, without the ellipsoid: sliding over it is chaotic for this cloth (moving one particle by 10 µm puts it 17 cm elsewhere 150 steps later). They stay as close as the CPU in float and in double do, 1.5 mm after 30 steps and a centimetre or two after 120 as the cloth lands.

## Known limitation

Each mode in the CUDA demo keeps its own copy of the cloth, so switching mode continues from wherever that mode last stopped.

_Last modified: 24 December 2026_
