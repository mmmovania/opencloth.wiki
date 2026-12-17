## Running the prebuilt programs

Download the zip from the latest [release](https://github.com/mmmovania/opencloth/releases), or clone the repository. The 64-bit Windows executables are in the `bin` folder, with the one DLL they need, `glew32.dll`. Double click any exe; start with `OpenCloth_App.exe`. The GPU methods need a GPU with OpenGL 3.3 and float render targets.

The 0.1 demos (`v0.1_demos/`, their solution `opencloth_v0.1.sln` and their executables) were removed after 0.4, since every method in them is now in the core, the apps and `demos/`. They are in the [`v0.4` tag](https://github.com/mmmovania/opencloth/tree/v0.4) and its release, with their build instructions in that tag's README.

## Building from source

There are two ways: the Visual Studio solution (Windows) and CMake (Windows, Linux and macOS). Both build the same sources.

### Visual Studio

1. Open `visual_studio_project\opencloth.sln` in Visual Studio 2019 or later: the [[OpenCloth App]] and the demos on the core (`demos\`).
2. Select **Release | x64** and build the solution.
3. Every program is written to `bin`. A post-build step copies the 64-bit GLEW DLL there as well, so the exe runs straight away, from Visual Studio (F5, which runs it inside `bin`) or by double clicking.

Notes:

* **Debug | x64** builds also go to `bin`, with a `_d` suffix (for example `OpenCloth_App_d.exe`), so they do not overwrite the Release builds. They are excluded from git.
* The projects stay next to their sources: the app's in `app\` and the demos on the core (`OpenCloth_Demo_*`) in `demos\`.
* The shared build settings (GLEW, GLM, the core's headers, the output folder and the post-build copy) live in `visual_studio_project\opencloth_common.props`. The core, GLFW and Dear ImGui with ImPlot are static library projects in the same folder (`opencloth_core`, `glfw`, `imgui`, under the solution's `libraries` folder), built once and linked, so each program's project lists only its own files.
* The dependencies are in `dep\`: GLEW, GLM, GLFW, Dear ImGui and ImPlot. Everything is x64 only.

### CMake

```
cmake -S . -B build
cmake --build build --config Release
```

The programs are written to `build/bin` (`build/bin/Release` with a Visual Studio generator), with the GLEW DLL from `dep\` on Windows:

```
cd build/bin
./OpenCloth_App
```

#### Dependencies

CMake uses a local copy of GLEW and GLM when it finds one:

| Platform | Local copies used | Notes |
|---|---|---|
| Windows | the prebuilt GLEW in `dep\` | Visual Studio 2019 or later, or MinGW-w64 |
| Linux | system packages: `sudo apt install build-essential cmake libglew-dev` | tested on Ubuntu 24.04 with GCC and Clang |
| macOS | Homebrew: `brew install cmake glew` | untested |
| all | GLM 0.9.0 in `dep/glm` | |

**Anything it does not find is downloaded automatically** while CMake configures, with git from GitHub, into `build/_deps`:

| Library | Downloaded version |
|---|---|
| GLEW | 2.2.0 (`Perlmint/glew-cmake`, GLEW with a CMake build), built as a static library |
| GLM | 0.9.5.4 (`g-truc/glm`), the last GLM that, like 0.9.0, takes angles in degrees |

This needs git and an internet connection. Two options control the downloads:

* `-DOPENCLOTH_DOWNLOAD_DEPS=OFF`: never download; CMake stops with an install hint when a library is missing.
* `-DOPENCLOTH_FORCE_DOWNLOAD=ON`: download both even when local copies exist, for example to build without `dep\` or without system packages.

Notes:

* GLM: newer versions than 0.9.5.4 take angles in radians instead of degrees, which would change the scenes, so a system GLM is never used. With the downloaded GLM 0.9.5.4 the compiler prints a note that degree angles are deprecated; it is harmless.
* The GLSL demo targets are called `OpenCloth_PBD_GLSL_GPGPU`, `OpenCloth_MassSpring_Verlet_GLSL_GPGPU` and `OpenCloth_ImplicitEuler_GLSL_GPGPU`, since CMake target names cannot contain brackets.
* With Mesa drivers, vsync limits the frame rate to the monitor's refresh. Run a program with `vblank_mode=0` in front to see the real simulation cost.

#### The OpenCloth app

CMake builds the [[OpenCloth App]] as `OpenCloth_App`. Its window library, GLFW, is built from `dep/glfw` unless GLFW 3.3 or later is installed; on Linux that needs the X11 development headers as well:

```
sudo apt install libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
```

`-DOPENCLOTH_APP=OFF` leaves the app out. In Visual Studio it is the `OpenCloth_App` project of the solution (x64 only).

The core computes in double precision; `-DOPENCLOTH_DOUBLE=OFF` switches it to float. Every test also runs with the core in float (see [[Core Library]]).

The demos on the core (`demos/`) build into the same `bin` as `OpenCloth_Demo_explicit_euler`, `_semi_implicit_euler`, `_verlet`, `_implicit_euler`, `_imex`, `_corotated_fem`, `_meshless_fem`, `_wind`, `_pbd` and `_self_collision`, with the three GLSL demos; `-DOPENCLOTH_DEMOS=OFF` leaves them out. They take `--frames N` and `--screenshot file.ppm` to run without a person.

#### Core library and tests

CMake also builds `opencloth_core` (`core/`), the code the demos share, with no OpenGL (see [[Core Library]]), and its tests. Run them with:

```
ctest --test-dir build
```

`test_solvers` checks the core's solvers against values recorded from the 0.1 demos, and `test_stability` runs every method without a window (the cloth falls onto the ellipsoid, is dragged around it and let go) and checks for NaNs, bounded energy and settling. `node web/app/test_stability.mjs` does the same for the web app. `-DOPENCLOTH_BUILD_TESTS=OFF` leaves the tests out.

`sh tools/check.sh` runs all of them; `git config core.hooksPath tools/hooks` makes git run it before every commit and every patch applied with `git am` (CMake must be on the PATH; Node.js for the web app's test). The core also builds on its own, without OpenGL or anything in `dep/`, for example on a headless machine:

```
cmake -S core -B build-core
cmake --build build-core
ctest --test-dir build-core
```

See [`core/README.md`](https://github.com/mmmovania/opencloth/blob/master/core/README.md).

## Controls

**OpenCloth app:** left drag on the cloth pulls a particle; left drag elsewhere turns the camera, right or middle drag moves it, and the wheel zooms. Space pauses, S steps when paused, R resets. Everything else is in its panels. See [[OpenCloth App]].

**Demos (`demos/`):** left drag on the cloth pulls a particle; left drag elsewhere turns the camera, right drag moves it, and the wheel zooms. Esc quits. A demo's own keys are at the top of its `main.cpp` and in its window title (for example `demos/corotated_fem`: 1 and 2 the scenes, Space stiffness warping; `demos/wind`: W, G and the arrow keys).

_Last modified: 17 December 2026_
