# Collision and events {#collision_and_events}

[TOC]

This page shows how to filter which colliders collide with each other, how to use triggers, and how to react to contacts and triggers.

## Collision layers {#collision_layers}

%Quanta uses the concept of Collision Layers. Each collider is on one of the 32 collision layers provided, numbered 0 to 31.
Layer 0 is the default.

Set a collider's layer with @ref Quanta::ColliderDescription::SetLayer "ColliderDescription::SetLayer",
or change it later with @ref Quanta::ColliderRef::SetLayer "ColliderRef::SetLayer".

@snippet collision_and_events.cpp layers

## Collision matrix {#collision_matrix}

The @ref Quanta::CollisionMatrix "CollisionMatrix" specifies which layers collide with each other. By default every layer collides with every layer.
Set/Change it in @ref Quanta::PhysicsWorldOptions::collisionMatrix "PhysicsWorldOptions::collisionMatrix" when creating the world,
or later with @ref Quanta::PhysicsWorld::SetWorldOptions "PhysicsWorld::SetWorldOptions".

@snippet collision_and_events.cpp matrix

### Ignoring single pairs {#collision_ignore}

To stop two specific colliders from colliding, without changing their layers, use
@ref Quanta::PhysicsWorld::IgnoreCollision "PhysicsWorld::IgnoreCollision". For example, a character and the weapon it holds.

@snippet collision_and_events.cpp ignore

## Triggers {#collision_triggers}

A trigger is a collider that doesn't actually collide with anything. Instead, it reports the colliders that enter it or leave it.
Use triggers for checkpoints, pickups, damage zones and doors that open when the player comes near.
Make a collider a trigger with @ref Quanta::ColliderDescription::SetTrigger "ColliderDescription::SetTrigger".

@snippet collision_and_events.cpp trigger

Triggers can be static or attached to a body. For now, triggers support only sphere, capsule and box as their shape.
Triggers are excluded from the attached rigidbody's automatic mass property computations.

## Events {#collision_events}

Events are collected during @ref Quanta::PhysicsWorld::TimeStep "TimeStep". Read them after the step:
they stay valid until the next one.

### Contact events {#collision_contact_events}

Contact events tell you when two colliders start or stop touching.
They are off by default to improve performance, since most colliders don't actually make use of them.
Turn them on per collider with @ref Quanta::ColliderDescription::SetContactEventsEnabled "SetContactEventsEnabled".
A pair is reported if either of its colliders has them on.

@snippet collision_and_events.cpp contact_events

Read them by calling @ref Quanta::PhysicsWorld::GetContactEvents "PhysicsWorld::GetContactEvents".
A @ref Quanta::ContactBeginEvent "ContactBeginEvent" can also give you the contact points, with the position, normal and the
impulse of the hit, for example to choose a sound's volume.

@snippet collision_and_events.cpp read_contacts

To check the contact points of any pair at any time, without events, use
@ref Quanta::PhysicsWorld::GetContactPoints "PhysicsWorld::GetContactPoints".

### Trigger events {#collision_trigger_events}

Triggers always report events. Read them with @ref Quanta::PhysicsWorld::GetTriggerEvents "PhysicsWorld::GetTriggerEvents".
To know what's inside a trigger right now instead, use @ref Quanta::PhysicsWorld::GetTriggerOverlaps "PhysicsWorld::GetTriggerOverlaps".

@snippet collision_and_events.cpp read_triggers

For softbodies, a trigger can also tell you which particles, segments or triangles are inside of it, by using the
@ref Quanta::PhysicsWorld::GetTriggerElements "PhysicsWorld::GetTriggerElements" function.

### Joint events {#collision_joint_events}

Joints report break events when they exceed their break threshold. See @ref joints_breaking.

## See also {#collision_see_also}

- @ref rigidbodies
- @ref joints
- @ref Colliders "Colliders API"
- @ref Events "Events API"
