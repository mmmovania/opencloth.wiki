# Building and Running

## Running the prebuilt demos

Download the zip from the latest [release](https://github.com/mmmovania/opencloth/releases), or clone the repository. The 64-bit Windows executables are in the `bin` folder together with everything they need at run time:

* `freeglut.dll` and `glew32.dll` (64-bit)
* `shaders\` — the GLSL shaders of the GPU demos
* `verlet_kernel.cl` — the OpenCL kernel of the CUDA/OpenCL demo

Double click any exe. The GPU demos need a GPU that supports framebuffer objects and multiple render targets. The CUDA demo additionally needs an NVIDIA GPU and driver (the CUDA runtime is linked statically, so no CUDA toolkit or DLL is needed to run it).

## Building from source

1. Open `opencloth\opencloth.sln` in Visual Studio 2019 or later.
2. Select **Release | x64** and build the solution.
3. Every demo is written to `bin`. A post-build step copies the 64-bit DLLs, the project's `shaders` folder and any `.cl` kernel there as well, so the exe runs straight away, from Visual Studio (F5, which runs it inside `bin`) or by double clicking.

Notes:

* **Debug | x64** builds also go to `bin`, with a `_d` suffix (for example `OpenCloth_Verlet_d.exe`), so they do not overwrite the Release builds. They are excluded from git.
* The CUDA demo (`OpenCloth_Verlet_CUDA_GLSL_OPENCL_CPU`) needs the **CUDA 11.8** toolkit to build. Its OpenCL path uses `OpenCL.lib` from the same toolkit.
* The shared build settings (include and library folders for freeglut, GLEW and GLM, output folder, post-build copy) live in `opencloth\opencloth_common.props`, which every project imports.
* The dependencies are in `dep\`: freeglut, GLEW and GLM.
* Win32 configurations are still present and build to `opencloth\Release` / `opencloth\Debug`; they need the 32-bit DLLs from `dep\`.

## Controls

| Input | Action |
|---|---|
| Left mouse drag | Rotate the camera |
| Middle mouse drag | Zoom |
| Click a cloth point and drag | Move that point |
| Space (GPU Verlet demos) | Switch mode: CPU/GPU in the GLSL demo; CPU, CPU optimized, GLSL, CUDA, OpenCL in the CUDA demo |
| Space (Co-rotated FEM) | Toggle stiffness warping |
| W (Wind) | Toggle wind |
| M (Texture mapped) | Toggle drawing the points |
| A / D (Meshless FEM) | Select the previous / next particle |
| F / J (Meshless FEM) | Show forces / Jacobians |
| X / S / E (Meshless FEM) | Choose the visualised quantity |
| , / . (Meshless FEM) | Decrease / increase Young's modulus |
| [ / ] (Meshless FEM) | Decrease / increase Poisson's ratio |
