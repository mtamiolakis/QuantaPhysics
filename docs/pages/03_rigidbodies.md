# Rigidbodies {#rigidbodies}

[TOC]

This page shows how to create rigidbodies, give them shapes and materials, and move them. 
For what a rigidbody is, see @ref concepts.

## Creating a rigidbody {#rigidbodies_create}

Describe the body with a @ref Quanta::RigidbodyDescription "RigidbodyDescription" and add it with @ref Quanta::PhysicsWorld::AddRigidbody "PhysicsWorld::AddRigidbody".
This places the rigidbody in the world, at the given spawn pose and returns its handle.
Note that a body has no collision of its own. To collide with the world, attach at least one collider.

@snippet rigidbodies.cpp create

The description may also set the starting velocities, damping, gravity scale, motion locks and sleep settings.

### Dynamic and kinematic {#rigidbodies_types}

- **Dynamic** (@ref Quanta::RigidbodyDescription::Dynamic "RigidbodyDescription::Dynamic(mass)"): moved by gravity, forces, contacts and joints. Used for anything that should react to the world.
- **Kinematic** (@ref Quanta::RigidbodyDescription::Kinematic "RigidbodyDescription::Kinematic()"): moved only by velocity applied at it directly. It pushes dynamic bodies as if it had infinite mass,
but nothing pushes it back. Use it for moving platforms, doors and animated objects.

@ref Quanta::RigidbodyRef::SetKinematic "RigidbodyRef::SetKinematic" switches the body between Dynamic and Kinematic at runtime.

### Static geometry {#rigidbodies_static}

Floors, walls and terrain don't need a body since they don't move at all. We add a plain collider, without attaching it to a body.

@snippet rigidbodies.cpp static

## Adding colliders {#rigidbodies_colliders}

A collider attaches geometry(a shape) to a body, at the given local pose relative to the body's origin. Multiple colliders can be added to one body in order to build
complex geometry. Shapes, may be shared by many colliders, to reduce memory usage.

@snippet rigidbodies.cpp colliders

For the available shapes, see @ref Shapes.

### Mass and inertia {#rigidbodies_mass}

By default, %Quanta uses automatic mass properties for rigidbodies. This means that the center of mass and inertia are computed automatically based on a body's
colliders. To use custom values you can use `SetCenterOfMass` and `SetInertiaTensor` on the @ref Quanta::RigidbodyDescription "description" or on the @ref Quanta::RigidbodyRef "RigidbodyRef".

## Surface materials {#rigidbodies_materials}

A @ref Quanta::SurfaceMaterialDescription "SurfaceMaterialDescription" sets friction, restitution (bounciness) and rolling resistance for a collider. 
Matierials are added to the world using @ref Quanta::PhysicsWorld::AddSurfaceMaterial "PhysicsWorld::AddSurfaceMaterial".
Add a material once and share its handle between colliders. Colliders without one use the default material.

@snippet rigidbodies.cpp material

## Moving bodies {#rigidbodies_moving}

### Forces and impulses {#rigidbodies_forces}

- **Forces and torques** (@ref Quanta::RigidbodyRef::ApplyForce "ApplyForce", @ref Quanta::RigidbodyRef::ApplyForceAtPoint "ApplyForceAtPoint", @ref Quanta::RigidbodyRef::ApplyTorque "ApplyTorque") act over the next step only. Apply them every step for continuous pushes, like thrusters or wind.
- **Impulses** (@ref Quanta::RigidbodyRef::ApplyLinearImpulse "ApplyLinearImpulse", @ref Quanta::RigidbodyRef::ApplyAngularImpulse "ApplyAngularImpulse", @ref Quanta::RigidbodyRef::ApplyImpulseAtPoint "ApplyImpulseAtPoint") change the velocity at once. Use them for one-off hits, jumps and explosions.

Applied away from the center of mass, forces and impulses will also spin the body.

@snippet rigidbodies.cpp forces

### Velocities {#rigidbodies_velocity}

@ref Quanta::RigidbodyRef::SetLinearVelocity "RigidbodyRef::SetLinearVelocity" and @ref Quanta::RigidbodyRef::SetAngularVelocity "RigidbodyRef::SetAngularVelocity" set the velocity directly. Setting it every step overrides contacts and joints, so prefer using forces.

### Moving kinematic bodies {#rigidbodies_kinematic}

@snippet rigidbodies.cpp kinematic_create

Move a kinematic body with @ref Quanta::RigidbodyRef::MoveKinematic "RigidbodyRef::MoveKinematic", giving the pose it should reach after the next step. It sets the velocities for you, so dynamic bodies standing on it are carried and pushed correctly. Call it every step while the body moves.

@snippet rigidbodies.cpp kinematic

@ref Quanta::RigidbodyRef::SetPose "RigidbodyRef::SetPose" teleports a body instead. Use it for respawns, not for movement, because bodies in the way aren't pushed.

## Damping and gravity scale {#rigidbodies_damping}

- **Linear and angular damping** slows a body down over time.
- **Gravity scale** multiplier for the world's gravity for one body: 0 makes it float, 2 makes it fall twice as fast.
- **Motion locks** stop a body from moving along or rotating around the given world axes. Use it for example to keep the body in a 2D plane.

## Sleeping {#rigidbodies_sleeping}

Bodies that stay almost still for a while fall asleep and cost almost nothing to simulate. Contacts, joints, forces and most setters wake them up again. Use      
@ref Quanta::RigidbodyRef::IsSleeping "RigidbodyRef::IsSleeping" to check if a body is sleeping, and @ref Quanta::RigidbodyRef::WakeUp "RigidbodyRef::WakeUp" to manually wake up a sleeping body. Additionally use @ref Quanta::RigidbodyRef::SetSleepVelocityThreshold "RigidbodyRef::SetSleepVelocityThreshold" and @ref Quanta::RigidbodyRef::SetSleepTime "RigidbodyRef::SetSleepTime" for adjusting the sleeping thresholds and making the body sleep sooner/later.

## Reading state {#rigidbodies_state}

After each step, you may read the pose through the body's @ref Quanta::RigidbodyRef "RigidbodyRef" and copy it to your render objects.

@snippet rigidbodies.cpp sync

## Removing a rigidbody {#rigidbodies_remove}

@ref Quanta::PhysicsWorld::RemoveRigidbody "PhysicsWorld::RemoveRigidbody" removes the body together with its colliders and joints. 
Its shapes stay in the world, so you can reuse them.

@snippet rigidbodies.cpp remove

After removal, the handle is released and may be reused by a new body.

## See also {#rigidbodies_see_also}

- @ref concepts
- @ref Rigidbodies "Rigidbodies API"
- @ref Shapes "Shapes API"
