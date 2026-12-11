# Forces and fields {#forces_and_fields}

[TOC]

This page shows how to push many bodies at once: with force fields like wind, water and custom gravity, and with explosions.
To push a single body, see @ref rigidbodies_forces.

## Force fields {#forces_fields}

A force field is a region that affects every body inside it, every step. It's described by a
@ref Quanta::ForceFieldDescription "ForceFieldDescription" with:
- A **region** (@ref Quanta::FieldRegion "FieldRegion"): everywhere, a sphere or a box.
- An **effect** (@ref Quanta::FieldEffect "FieldEffect"): what it does to the bodies inside.
- A **falloff**: whether the strength fades towards the region's edge.
- A **layer mask**: the layers it affects.

Add it with @ref Quanta::PhysicsWorld::AddForceField "PhysicsWorld::AddForceField".

### Water {#forces_water}

A fluid effect slows bodies down with drag and lift, based on their shape. With buoyancy on, it also floats bodies that are
lighter than the fluid. For a box region, the top face is the fluid's surface.

@snippet forces.cpp water

### Wind {#forces_wind}

A fluid with a velocity pushes bodies along with it. Wind is air that moves, usually without buoyancy.

@snippet forces.cpp wind

### Gravity {#forces_gravity}

Gravity effects replace the world's gravity inside the region: a fixed direction with
@ref Quanta::FieldEffect::Gravity "FieldEffect::Gravity", or towards a center with
@ref Quanta::FieldEffect::RadialGravity "FieldEffect::RadialGravity", for planets. Where gravity fields overlap, the one with the
highest priority wins.

@snippet forces.cpp gravity

### Forces and accelerations {#forces_force}

Force effects push every body with the same force, so light bodies move more. Acceleration effects move every body the same,
whatever its mass. Both come in a directional version and a radial version, which pushes away from the region's center,
or pulls in with a negative strength.

@snippet forces.cpp force

### Changing fields at runtime {#forces_runtime}

A @ref Quanta::ForceFieldRef "ForceFieldRef" moves a field or changes its effect, for example to make a gust of wind that
follows the player.

@snippet forces.cpp move_field

## Explosions {#forces_explosions}

@ref Quanta::PhysicsWorld::Explode "PhysicsWorld::Explode" pushes every body near a point away from it, once.
An @ref Quanta::Explosion "Explosion" has full strength up to its radius, and fades to zero over its falloff distance.
Its strength is an impulse per area, so bodies with more surface facing the blast are pushed harder.

@snippet forces.cpp explosion

## Fluid forces on single bodies {#forces_fluid_single}

To apply a fluid's drag and lift to one body without a field, use @ref Quanta::RigidbodyRef::ApplyFluidForce "RigidbodyRef::ApplyFluidForce".
Like other forces, it only lasts for the next step.

@snippet forces.cpp fluid_force

## See also {#forces_see_also}

- @ref rigidbodies
- @ref collision_and_events
- @ref Forces "Forces API"
