## Running the prebuilt demos

Download the zip from the latest [release](https://github.com/mmmovania/opencloth/releases), or clone the repository. The 64-bit Windows executables are in the `bin` folder together with everything they need at run time:

* `freeglut.dll` and `glew32.dll` (64-bit)
* `shaders\` — the GLSL shaders of the GPU demos
* `verlet_kernel.cl` — the OpenCL kernel of the CUDA/OpenCL demo

Double click any exe. The GPU demos need a GPU that supports framebuffer objects and multiple render targets. The CUDA demo additionally needs an NVIDIA GPU and driver (the CUDA runtime is linked statically, so no CUDA toolkit or DLL is needed to run it).

## Building from source

There are two ways: the Visual Studio solution (Windows) and CMake (Windows, Linux and macOS). Both build the same sources.

### Visual Studio

1. Open `opencloth\opencloth.sln` in Visual Studio 2019 or later.
2. Select **Release | x64** and build the solution.
3. Every demo is written to `bin`. A post-build step copies the 64-bit DLLs, the project's `shaders` folder and any `.cl` kernel there as well, so the exe runs straight away, from Visual Studio (F5, which runs it inside `bin`) or by double clicking.

Notes:

* **Debug | x64** builds also go to `bin`, with a `_d` suffix (for example `OpenCloth_Verlet_d.exe`), so they do not overwrite the Release builds. They are excluded from git.
* The CUDA demo (`OpenCloth_Verlet_CUDA_GLSL_OPENCL_CPU`) needs the **CUDA 11.8** toolkit to build. Its OpenCL path uses `OpenCL.lib` from the same toolkit.
* The shared build settings (include and library folders for freeglut, GLEW and GLM, output folder, post-build copy) live in `opencloth\opencloth_common.props`, which every project imports.
* The dependencies are in `dep\`: freeglut, GLEW and GLM.
* Win32 configurations are still present and build to `opencloth\Release` / `opencloth\Debug`; they need the 32-bit DLLs from `dep\`.

### CMake

```
cmake -S . -B build
cmake --build build --config Release
```

The demos are written to `build/bin` (`build/bin/Release` with a Visual Studio generator), together with the GPU demos' `shaders/` folder, `verlet_kernel.cl` and, on Windows, the freeglut and GLEW DLLs. Run a demo from that folder, since the GPU demos load their shaders from the working folder:

```
cd build/bin
./OpenCloth_ImplicitEuler
```

Dependencies per platform:

| Platform | Install first | Notes |
|---|---|---|
| Windows | CMake (Visual Studio 2019 or later, or MinGW-w64) | uses the prebuilt freeglut and GLEW in `dep\` |
| Linux | `sudo apt install build-essential cmake freeglut3-dev libglew-dev` | tested on Ubuntu 24.04 with GCC and Clang |
| macOS | `brew install cmake freeglut glew` | untested; freeglut on macOS needs XQuartz |

Notes:

* Every platform uses the **GLM 0.9.0** in `dep/glm`, not a system GLM. Newer GLM versions take angles in radians instead of degrees, which would change the demos.
* The CUDA demo is built only when CMake finds both the CUDA toolkit and OpenCL. `-DOPENCLOTH_CUDA=OFF` skips it.
* The GLSL demo target is called `OpenCloth_Verlet_GLSL_GPGPU`, since CMake target names cannot contain brackets.
* Outside Windows the demos get the few Windows functions they use (`QueryPerformanceCounter`, `Sleep`, `sprintf_s`, ...) from `common/portable.h`.
* With Mesa drivers, vsync limits the frame rate to the monitor's refresh. Run a demo with `vblank_mode=0` in front to see the real simulation cost.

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
