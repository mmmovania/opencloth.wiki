The OpenCloth app (`app/`) shows the methods of the [[Core Library]] in one window: choose a method, change its parameters while it runs, pause, step or reset it, pull the cloth with the mouse, and compare how long each method takes. It is built with GLFW, Dear ImGui, ImPlot and OpenGL 3.3, all included in `dep/`.

![The OpenCloth app: explicit Euler, with a particle pulled by the mouse spring](images/opencloth-app.png)

## Methods

Each method runs the 0.1 demos' scene (a 4 m cloth held at two corners above an ellipsoid) with that demo's default parameters, so it starts out exactly as its standalone demo does. The positions match the 0.1 demos to the last bit.

| Method | Solver | Defaults |
|---|---|---|
| Explicit Euler | explicit Euler, midpoint or RK4, Provot strain limiting | 48 substeps, ks 500/500/600 N/m, kd -1, air drag -1.25 /s |
| Verlet | position Verlet, positions-only strain limiting | 24 substeps, kd -0.25, air drag -1.25 /s |
| Implicit Euler | backward Euler (Baraff and Witkin), conjugate gradients | one step per 1/60 s, kd -2, no air drag |
| PBD | position based dynamics: distance and triangle bending constraints | 10 iterations, stretch 1, bending 0.5 |

## Using it

* **Method**: the selector at the top. Switching restarts the simulation.
* **Pause, Step, Reset**: buttons, or Space, S (when paused) and R.
* **Scene**: quads per side and fabric weight (both restart the simulation), and the ellipsoid on or off. All methods share the scene, so they can be compared.
* **Display**: the cloth's surface, its edges and its particles.
* **Solver**: the method's own parameters (substeps, stiffness, damping, iterations, the integrator, strain limiting, the mouse spring), applied while it runs.
* **Timing**: a plot of the simulation time of each frame for the current method, and a bar chart of the mean time per 1/60 s step of every method that has run. Switch between methods to compare them.
* **Mouse**: left drag on the cloth pulls a particle: a damped spring for the force-based methods, a constraint for PBD; a pinned corner follows the mouse directly. Left drag elsewhere turns the camera, right or middle drag moves it, and the wheel zooms.

The app picks a particle along the ray from the camera through the mouse (`opencloth::PickParticleOnRay`), so it does not need to read the depth buffer as the GLUT demos do.

## How it is built

Every method implements one small interface, `Method` (`app/method.h`):

| Function | |
|---|---|
| `Init()` | builds the scene and the solver; also called by Reset |
| `Step(dt)` | advances the simulation by one fixed step |
| `Render(renderer, camera)` | draws the simulation |
| `DrawUI()` | draws the method's sliders in the app's panel |
| `OnMouse(event)` | picking and dragging, from the mouse ray |

The app owns the window, the camera, the panels, the fixed time step and the timing. The cloth methods derive from `ClothMethod`, which provides the scene, drawing and the mouse, so a method file holds little more than its step, a few calls into the core:

```cpp
for (int s = 0; s < substeps_; s++) {
    opencloth::ComputeForces(p, springs_, forces_, mouse, f_);
    opencloth::IntegrateExplicitEuler(p, f_, h);
    CollideScene(p.x.data(), p.y.data(), p.z.data(),
                 [&](std::size_t i) { p.vx[i] = p.vy[i] = p.vz[i] = 0; });
    opencloth::LimitStrain(p, springs_, h, max_stretch_);
}
```

Adding a method takes a class in `app/methods/`, a line in `MakeMethods()` in `app/main.cpp`, and the file in `CMakeLists.txt` and `OpenCloth_App.vcxproj`. See [`app/README.md`](https://github.com/mmmovania/opencloth/blob/master/app/README.md).

## Building and running

* **Visual Studio:** build the `OpenCloth_App` project of `opencloth\opencloth.sln` as Release | x64. It is written to `bin\` with the other demos.
* **CMake:** built with everything else; run `build/bin/OpenCloth_App`. GLFW is built from `dep/glfw` unless GLFW 3.3 or later is installed. On Linux that needs the X11 development headers: `sudo apt install libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev`. `-DOPENCLOTH_APP=OFF` leaves the app out.
* **Without a screen:** `--method N` starts with method N, `--frames N` quits after N frames (stepping exactly 1/60 s each), and `--screenshot file.ppm` saves the last frame. Under Linux, `xvfb-run` provides a virtual display.

_Last modified: 15 December 2026_
