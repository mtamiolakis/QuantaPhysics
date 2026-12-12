# Overview {#mainpage}

%Quanta is a high-performance C++ physics engine for games. It simulates rigidbodies, softbodies, cloth and ropes in a single world, using a multithreaded XPBD solver designed for large scenes.

## Features

- **Rigidbodies** with spheres, boxes, capsules, convex hulls, triangle meshes and height fields.
- **Softbodies**: volumetric bodies from tetrahedral meshes, cloth and ropes, all colliding with each other and with rigidbodies.
- **Joints**: distance, fixed, ball, hinge and slider joints, with limits, motors and break thresholds.
- **Queries**: raycasts, shape casts and overlap tests.
- **Events**: contacts, triggers and joints passing their break threshold.
- **Forces**: explosions, fluid forces and force fields.
- Sleeping, collision layers, surface materials and debug drawing.

## Where to start

- @ref getting_started &ndash; add %Quanta to your project and run your first simulation.
- @ref concepts &ndash; how the API fits together: descriptions, handles, refs, shapes and colliders.
- [API Reference](topics.html) &ndash; the whole public API, grouped by feature.