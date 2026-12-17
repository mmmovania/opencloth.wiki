## Running the prebuilt demos

Download the zip from the latest [release](https://github.com/mmmovania/opencloth/releases), or clone the repository. The 64-bit Windows executables are in the `bin` folder together with everything they need at run time:

* `freeglut.dll` and `glew32.dll` (64-bit)
* `shaders\` — the GLSL shaders of the GPU demos
* `verlet_kernel.cl` — the OpenCL kernel of the CUDA/OpenCL demo

Double click any exe. The GPU demos need a GPU that supports framebuffer objects and multiple render targets. The CUDA demo additionally needs an NVIDIA GPU and driver (the CUDA runtime is linked statically, so no CUDA toolkit or DLL is needed to run it).

## Building from source

There are two ways: the Visual Studio solutions (Windows) and CMake (Windows, Linux and macOS). Both build the same sources.

### Visual Studio

1. Open a solution from `visual_studio_project\` in Visual Studio 2019 or later: `opencloth.sln` for the [[OpenCloth App]] and the demos on the core (`demos\`), or `opencloth_v0.1.sln` for the 0.1 demos.
2. Select **Release | x64** and build the solution.
3. Every demo is written to `bin`. A post-build step copies the 64-bit DLLs, the project's `shaders` folder and any `.cl` kernel there as well, so the exe runs straight away, from Visual Studio (F5, which runs it inside `bin`) or by double clicking.

Notes:

* **Debug | x64** builds also go to `bin`, with a `_d` suffix (for example `OpenCloth_Verlet_d.exe`), so they do not overwrite the Release builds. They are excluded from git.
* The projects stay next to their sources: the 0.1 demos' in `v0.1_demos\`, one folder per demo (each also with a solution of its own), the app's in `app\` and the demos on the core (`OpenCloth_Demo_*`) in `demos\`.
* The CUDA demo (`OpenCloth_Verlet_CUDA_GLSL_OPENCL_CPU`) needs a **CUDA toolkit** with its Visual Studio integration; the project uses the newest one it finds (or the one in `CUDA_PATH`, if Visual Studio has it). Its OpenCL path uses `OpenCL.lib` from the same toolkit. Without CUDA the solution still loads and the other demos build.
* The shared build settings (include and library folders for freeglut, GLEW and GLM, output folder and post-build copy) live next to the solutions, in `visual_studio_project\opencloth_v0.1_common.props` for the 0.1 demos and `visual_studio_project\opencloth_common.props` for the app and `demos\`. In `opencloth.sln` the core, GLFW and Dear ImGui with ImPlot are static library projects in the same folder (`opencloth_core`, `glfw`, `imgui`, under the solution's `libraries` folder), built once and linked, so each program's project lists only its own files. The 0.1 demos still compile the core's sources themselves.
* The dependencies are in `dep\`: freeglut, GLEW and GLM.
* The 0.1 demos still have Win32 configurations, which build to `visual_studio_project\Release` / `visual_studio_project\Debug`; they need the 32-bit DLLs from `dep\`. The app and `demos\` are x64 only.

### CMake

```
cmake -S . -B build
cmake --build build --config Release
```

The demos are written to `build/bin` (`build/bin/Release` with a Visual Studio generator), together with the GPU demos' `shaders/` folder, `verlet_kernel.cl` and, on Windows, the freeglut and GLEW DLLs from `dep\`. Run a demo from that folder, since the GPU demos load their shaders from the working folder:

```
cd build/bin
./OpenCloth_ImplicitEuler
```

#### Dependencies

The demos need freeglut, GLEW and GLM. CMake uses a local copy of each when it finds one:

| Platform | Local copies used | Notes |
|---|---|---|
| Windows | the prebuilt freeglut and GLEW in `dep\` | Visual Studio 2019 or later, or MinGW-w64 |
| Linux | system packages: `sudo apt install build-essential cmake freeglut3-dev libglew-dev` | tested on Ubuntu 24.04 with GCC and Clang |
| macOS | Homebrew: `brew install cmake freeglut glew` | untested; freeglut on macOS needs XQuartz |
| all | GLM 0.9.0 in `dep/glm` | |

**Anything it does not find is downloaded automatically** while CMake configures, with git from GitHub, into `build/_deps`, and built as a static library (so no DLLs are needed for it):

| Library | Downloaded version |
|---|---|
| freeglut | 3.6.0 (`freeglut/freeglut`) |
| GLEW | 2.2.0 (`Perlmint/glew-cmake`, GLEW with a CMake build) |
| GLM | 0.9.5.4 (`g-truc/glm`), the last GLM that, like 0.9.0, takes angles in degrees |

This needs git and an internet connection. Building freeglut on Linux needs the X11 development headers (`sudo apt install libx11-dev libxext-dev`; `libxrandr-dev` and `libxi-dev` are optional). Two options control the downloads:

* `-DOPENCLOTH_DOWNLOAD_DEPS=OFF`: never download; CMake stops with an install hint when a library is missing.
* `-DOPENCLOTH_FORCE_DOWNLOAD=ON`: download all three even when local copies exist, for example to build without `dep\` or without system packages.

Notes:

* GLM: newer versions than 0.9.5.4 take angles in radians instead of degrees, which would change the demos, so a system GLM is never used. With the downloaded GLM 0.9.5.4 the compiler prints a note that degree angles are deprecated; it is harmless.
* With Visual Studio and downloaded libraries, the `#pragma comment(lib, ...)` lines for freeglut and `glew32.lib` are switched off, since CMake links the static libraries itself.
* The CUDA demo is built only when CMake finds both the CUDA toolkit and OpenCL. `-DOPENCLOTH_CUDA=OFF` skips it.
* The GLSL demo target is called `OpenCloth_Verlet_GLSL_GPGPU`, since CMake target names cannot contain brackets.
* Outside Windows the demos get the few Windows functions they use (`QueryPerformanceCounter`, `Sleep`, `sprintf_s`, ...) from `v0.1_demos/common/portable.h`.
* With Mesa drivers, vsync limits the frame rate to the monitor's refresh. Run a demo with `vblank_mode=0` in front to see the real simulation cost.

#### The OpenCloth app

CMake builds the [[OpenCloth App]] as `OpenCloth_App`. Its window library, GLFW, is built from `dep/glfw` unless GLFW 3.3 or later is installed; on Linux that needs the X11 development headers as well:

```
sudo apt install libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
```

`-DOPENCLOTH_APP=OFF` leaves the app out. In Visual Studio it is the `OpenCloth_App` project of the solution (x64 only).

The core computes in double precision; `-DOPENCLOTH_DOUBLE=OFF` switches it to float. The 0.1 demos always use the core in float (see [[Core Library]]).

The demos on the core (`demos/`) build into the same `bin` as `OpenCloth_Demo_explicit_euler`, `_verlet`, `_implicit_euler` and `_pbd`; `-DOPENCLOTH_DEMOS=OFF` leaves them out. They take `--frames N` and `--screenshot file.ppm` to run without a person.

#### Core library and tests

CMake also builds `opencloth_core` (`core/`), the code the demos share, with no OpenGL (see [[Core Library]]), and its tests. Run them with:

```
ctest --test-dir build
```

`test_solvers` checks the core's solvers against the 0.1 demos, and `test_stability` runs every method without a window (the cloth falls onto the ellipsoid, is dragged around it and let go) and checks for NaNs, bounded energy and settling. `node web/app/test_stability.mjs` does the same for the web app. `-DOPENCLOTH_BUILD_TESTS=OFF` leaves the tests out.

`sh tools/check.sh` runs all of them; `git config core.hooksPath tools/hooks` makes git run it before every commit and every patch applied with `git am` (CMake must be on the PATH; Node.js for the web app's test). The core also builds on its own, without OpenGL or anything in `dep/`, for example on a headless machine:

```
cmake -S core -B build-core
cmake --build build-core
ctest --test-dir build-core
```

See [`core/README.md`](https://github.com/mmmovania/opencloth/blob/master/core/README.md).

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

_Last modified: 17 December 2026_
