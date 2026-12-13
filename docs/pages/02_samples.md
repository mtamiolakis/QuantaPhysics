# Samples {#samples}

[TOC]

%Quanta comes with an interactive samples app: over 30 demos of its features, from stacking and ragdolls to cloth, jelly and water.
Every demo has a panel to change its settings while it runs, and you can grab bodies with the mouse.

## Building the samples {#samples_build}

The samples are built when %Quanta is the top-level project, or when `QUANTA_BUILD_SAMPLES` is on.
They download raylib and Dear ImGui with CMake's FetchContent, so the first configure needs an internet connection.

```
git clone --recursive https://github.com/mtamiolakis/QuantaPhysics.git
cd QuantaPhysics
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

On Windows you can run one of these scripts instead of the two CMake commands:

- `build.bat` builds the engine, the tests and the samples in Release.
- `generate_vs_projects.bat` generates a Visual Studio solution in the `build` folder.

The samples app is `QuantaSamples`, in `build/bin` (`build/bin/Release` with Visual Studio). Use a Release build: Debug builds are many times slower.

## Controls {#samples_controls}

- **Right mouse button + W/A/S/D/Q/E:** fly the camera. Hold Shift to move faster.
- **Middle mouse button:** pan the camera.
- **Left click:** grab a body and drag it around.
- **Ctrl + left click:** inspect a body in the Inspector panel.
- **B:** throw a ball toward the mouse. Its radius, mass and speed are in the demo's panel.
- **Demos menu:** switch between demos.

Some demos may have additional controls. These are shown in the demo panel.

The step time in the top right corner is the time of @ref Quanta::PhysicsWorld::TimeStep "TimeStep" alone.

## Rigidbodies {#samples_rigidbodies}

@htmlonly
<video src="pyramid_and_dominoes.mp4" autoplay loop muted playsinline width="80%"></video>
@endhtmlonly

- **Dominoes:** a long line of dominoes toppling.
- **Pyramid:** a pyramid of 1275 boxes that stands still under its own weight.
- **Stacking:** a tower of cubes, a log cabin tower of beams and a tower of capsules lying on their side, all standing still.
- **Rigid Joints:** one exhibit per joint type, a rope bridge and a pile of ragdolls.
- **Friction:** boxes sliding down ramps with different friction.
- **Restitution:** balls bouncing with different restitution.
- **Rolling Resistance:** balls rolling to a stop at different rates.
- **Convex Shapes:** rocks with convex hull shapes, built from a model's vertices.
- **Terrain Mesh:** spheres dropped on a static triangle mesh.
- **Height Field:** rocks dropped on a height field terrain built from a 16-bit height map, with a hole they can fall through.
- **Collision Filtering:** bodies on different layers that pass through each other.
- **Axis Locks:** shapes locked to a plane, and boxes locked on one axis each.
- **Dzhanibekov Effect:** a spinning body in zero gravity flipping over and over, with the gyroscopic term on.

## Softbodies {#samples_softbodies}

@htmlonly
<video src="cloths_and_softbodies.mp4" autoplay loop muted playsinline width="80%"></video>
@endhtmlonly

- **Ropes:** ropes pinned at one or both ends, a loop on a bar, a box of noodles and a crate hung by four ropes.
- **Cloth:** cloths falling on a ball.
- **Hammock:** a cloth hammock that bodies are dropped on, showing two-way interaction.
- **Elasticity:** the same jelly twice, with edge and volume constraints and with elasticity constraints.
- **Mesh Binding:** a detailed surface mesh drawn on a coarse tetrahedral softbody.
- **Mesh Ramp:** soft tori rolling like wheels on a triangle mesh ramp.

## Forces {#samples_forces}

@htmlonly
<video src="force_fields.mp4" autoplay loop muted playsinline width="80%"></video>
@endhtmlonly

- **Fluids:** a wind tunnel and a pool of water, with floating bodies.
- **Planetoids:** small planets with their own gravity, and a room where gravity points up.
- **Magnet Crane:** a crane you drive, with a magnet field that pulls metal crates.
- **Demolition:** press Space to fire bombs that explode after a short fuse.

## Events {#samples_events}

- **Contact Events:** bodies that change color while they touch, with their contact points drawn.
- **Trigger Events:** a trigger volume that reports the bodies inside it.
- **Joint Events:** breakable joints that are removed when they break.

## Queries {#samples_queries}

- **Raycasts:** rays cast from all around at a spinning box or a softbody ball.
- **Shapecasts:** spheres, boxes and capsules swept at a target.
- **Overlaps:** a probe shape that highlights the colliders and particles it overlaps.

## Benchmarks {#samples_benchmarks}

@htmlonly
<video src="benchmarks.mp4" autoplay loop muted playsinline width="80%"></video>
@endhtmlonly

Large scenes that keep moving, for measuring performance. Run them from the **Benchmark** menu, which records the step times to a CSV file.

- **Ragdoll Tumbler:** a washing-machine drum full of ragdolls, spun by a hinge motor.
- **Rigidbody Pile:** boxes, spheres and capsules falling through pegs into an arena.
- **Softbody Bowl:** a bowl filled with pentapuses, tori and balls.
- **Softbody Tumbler:** the ragdoll drum, filled with softbodies.

## See also {#samples_see_also}

- @ref getting_started
- @ref performance
