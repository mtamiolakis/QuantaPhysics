# Tuning and performance {#performance}

[TOC]

This page shows the settings that trade quality for speed, and how to keep large scenes fast.

## Measuring {#performance_measuring}

Measure before tuning, and always in a Release build. Debug builds may be many times slower and don't reflect real performance,
since they also assert and perform valdity checks. Time @ref Quanta::PhysicsWorld::TimeStep "TimeStep" alone, averaged over many steps, since single steps vary.

@snippet performance.cpp measure

The samples show the step time in the top right corner. Experimenting on samples is a quick way to compare settings on a known scene.

## Substeps {#performance_substeps}

@ref Quanta::PhysicsWorldOptions::solverSubsteps "PhysicsWorldOptions::solverSubsteps" splits every step into smaller ones.
More substeps make stacks, joints, ropes and cloth stiffer and more stable, but the solver's cost grows with them.
The default of 4 suits most games. Raise it for tall stacks, long chains or high-resolution cloths.
Lower it for simple scenes, where a little softness in stacks and joints isn't noticeable.

@snippet performance.cpp substeps

It is recommended to always start from @ref Quanta::PhysicsWorldOptions::Default "PhysicsWorldOptions::Default", which work fine for the most
common simulation scenarios.

## Threads {#performance_threads}

The step runs on several threads. @ref Quanta::PhysicsWorldConfiguration::workerCount "PhysicsWorldConfiguration::workerCount"
sets how many, counting the thread that calls `TimeStep`. By default it's one less than the available hardware threads, 
leaving that one free for your game and other background tasks. Lower it if your game needs the cores for other work.

@snippet performance.cpp configuration

### Using your own job system {#performance_job_system}

If your application has its own job system, %Quanta can run its parallel work there.
Set the two callbacks in @ref Quanta::JobSystem "JobSystem", and set `workerCount` to the most jobs that can run at once.
If a custom JobSystem is not set, %Quanta will use its own internal threading system.

## SIMD level {#performance_simd}

%Quanta is built for one SIMD instruction set, chosen with the `QUANTA_SIMD` CMake option (see @ref build_options).
The default, AVX2, runs on almost every x64 CPU from the last ten years.

## Sleeping {#performance_sleeping}

Bodies that stay still fall asleep, and sleeping bodies cost almost nothing. Most game scenes are mostly asleep, so sleeping is
the biggest saving in large scenes. Keep @ref Quanta::PhysicsWorldOptions::enableSleeping "enableSleeping" on, and avoid waking bodies
needlessly: setting a pose, velocity or force every step keeps a body awake. 
For bodies that are slow to settle, lower the sleep thresholds on the body (see @ref rigidbodies_sleeping).

## Collision detection {#performance_collision}

- **Speculative and discrete:** by default, rigidbodies use speculative contacts, so fast bodies don't pass through thin colliders.
  For bodies that are never fast, like debris, @ref Quanta::CollisionDetectionMode "CollisionDetectionMode::Discrete" is a little cheaper.
- **Shapes:** spheres, capsules and boxes are the fastest shapes. Use convex hulls for the rest, and triangle meshes only for static geometry.
- **Layers:** colliders that never need to collide shouldn't. The collision matrix removes whole groups of pairs early (see @ref collision_matrix).
- **Contact events:** turn them on only for the colliders you actually need them.

## Softbodies {#performance_softbodies}

Softbodies cost more than rigidbodies, and their cost grows with their particles and constraints.
- Instead of using a high resolution simulation mesh, try to use a low-resolution simulation mesh, if the look allows it, coupled with a high resolution render mesh, binded with an embedding (see @ref softbodies_rendering).
- Self collision is the most expensive part of a softbody. Turn it on only for bodies that fold into themselves.
- Elasticity constraints are more accurate than edge and volume constraints, but may cost more, depending on the model. Compare the two before switching.

## Scale and speed {#performance_scale}

%Quanta works best with objects from about 0.1 to 10 meters in size. Very small or very fast objects need more substeps to stay stable.
The velocity clamps in @ref Quanta::PhysicsWorldOptions "PhysicsWorldOptions" stop bodies from reaching speeds that would make the
simulation unstable.

## See also {#performance_see_also}

- @ref getting_started
- @ref World "World API"
