## Wind

Wind is just another external force. It is added in `ComputeForces`, next to gravity. `OpenCloth_ExplicitEuler_Wind` treats the wind as an acceleration, like gravity, so both are scaled by the particle mass. Press W to toggle it.

```cpp
for (i = 0; i < total_points; i++) {
    F[i] = glm::vec3(0);
    if (i is not pinned)
        F[i] += (gravity + wind * bWind) * mass;
    F[i] += DEFAULT_DAMPING * V[i];
}
```

Note the brackets: `gravity + wind * bWind * mass` would scale only the wind by the mass. Gravity would then be added as a force without the mass, and with 0.01 kg particles the cloth would fall 100 times too fast.

A more physical model applies the wind per triangle, proportional to the triangle's area and to the component of the relative wind velocity along its normal. The simple version above is enough to show how external forces enter the simulation. Since 0.4 the core has that model, with gusts, for every method: see [[Wind]].

## Collision with an ellipsoid

All demos collide the cloth with an arbitrarily oriented ellipsoid and with the floor (y = 0). The ellipsoid is stored as a transform `ellipsoid` that maps the unit sphere onto it. In OpenCloth it is a translation to (0, 2, 0), a 45° rotation about x, and a scale of (1, 1, 0.5). Its inverse `inverse_ellipsoid` maps the ellipsoid back onto the unit sphere.

A point collides if the inverse transform puts it inside radius 1. It is then pushed out to the sphere's surface in that space, and the push is transformed back. This is how the 0.1 demos wrote it:

```cpp
void EllipsoidCollision() {
    for (size_t i = 0; i < total_points; i++) {
        glm::vec4 X_0 = inverse_ellipsoid * glm::vec4(X[i], 1);
        glm::vec3 delta0 = glm::vec3(X_0);
        float distance = glm::length(delta0);
        if (distance < 1.0f) {
            delta0 = (1.0f - distance) * delta0 / distance;
            glm::vec3 delta = glm::vec3(ellipsoid * glm::vec4(delta0, 0.0f));  // w = 0: a direction
            X[i] += delta;
            V[i] = glm::vec3(0);      // Verlet: X_last[i] = X[i]
        }
    }
}
```

Setting the velocity to zero stops the point from popping out again on the next step. For Verlet, setting `X_last = X` does the same.

Since 0.2 the test and the push are in the core (`opencloth/colliders.h`, see [[Core Library]]), and each demo only says what happens to a particle that was pushed out:

```cpp
opencloth::Ellipsoid collider = opencloth::MakeEllipsoid(ellipsoid, inverse_ellipsoid, radius);
opencloth::CollideEllipsoid(collider, X.x, X.y, X.z, total_points,
    [](size_t i) { V[i] = glm::vec3(0); });     // Verlet: X_last[i] = X[i]
```

The floor is `opencloth::Ground` in the same header, with an optional friction that the self-collision demos use. The GPU versions do exactly this in the Verlet shader and kernels, using a small helper that multiplies by a column-major 4×4 matrix. The demos draw the ellipsoid with `glutWireSphere` under the `ellipsoid` transform.

One OpenGL pitfall: `glutWireSphere` passes its vertices as a client-memory pointer. If a vertex buffer is still bound to `GL_ARRAY_BUFFER`, OpenGL treats that pointer as an offset into the buffer, and the sphere does not appear. Unbind the buffer (`glBindBuffer(GL_ARRAY_BUFFER, 0)`) after drawing the cloth.

## Beyond this

The demos collide with an ellipsoid and the floor. Only `OpenCloth_PBD_SelfCollision` stops the cloth passing through itself; see [[PBD Self-Collision]]. For more general collision detection and response, good starting points are:

* X. Provot, [Collision and self-collision handling in cloth model dedicated to design garments](http://graphics.stanford.edu/courses/cs468-02-winter/Papers/Collisions_vetements.pdf)
* Chapter 8 of *Cloth Modeling and Animation* (Eischen et al.), which the authors shared [online](http://legacy.mae.ncsu.edu/directories/faculty/eischen/AKPeters-Chap8.pdf)

_Last modified: 17 December 2026_
