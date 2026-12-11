# Queries {#queries}

[TOC]

This page shows how to ask the world questions: what a ray hits, where a moving shape stops, and what's inside an area.
Use queries for shooting, line of sight, ground checks, picking objects with the mouse and explosions.

Queries see the world as it is now, including bodies and particles you moved since the last step.

## Raycasts {#queries_raycast}

A ray starts at an origin, goes along a direction and reaches up to a distance. @ref Quanta::PhysicsWorld::Raycast "PhysicsWorld::Raycast"
finds the nearest collider it hits. The @ref Quanta::RaycastResult "RaycastResult" gives the distance, the point and the surface normal,
and the collider and body that were hit.

@snippet queries.cpp raycast

### Any and All {#queries_any_all}

Every cast comes in three versions:
- **Nearest** (`Raycast`): the closest hit.
- **Any** (@ref Quanta::PhysicsWorld::RaycastAny "RaycastAny"): stops at the first hit found, which isn't necessarily the closest.
  It's faster, so use it when you only need to know whether something is in the way, like line of sight.
- **All** (@ref Quanta::PhysicsWorld::RaycastAll "RaycastAll"): every hit, sorted nearest first.

@snippet queries.cpp raycast_any

@snippet queries.cpp raycast_all

## Shape casts {#queries_shapecast}

A shape cast moves a sphere, capsule or box along a path and finds what it hits first:
@ref Quanta::PhysicsWorld::Spherecast "Spherecast", @ref Quanta::PhysicsWorld::Capsulecast "Capsulecast" and
@ref Quanta::PhysicsWorld::Boxcast "Boxcast". Use them when a thin ray isn't enough, like checking where a character would land or
whether it fits through a gap.

The @ref Quanta::ShapecastResult "ShapecastResult" also tells you if the shape already overlapped something at the start.

@snippet queries.cpp shapecast

Shape casts also have Any and All versions.

## Overlaps {#queries_overlap}

An overlap test finds every collider touching a shape at a pose:
@ref Quanta::PhysicsWorld::OverlapSphere "OverlapSphere", @ref Quanta::PhysicsWorld::OverlapCapsule "OverlapCapsule" and
@ref Quanta::PhysicsWorld::OverlapBox "OverlapBox". Use them for area effects, or to check if a spot is free before spawning something.

@snippet queries.cpp overlap

For an area you check every frame, a trigger collider is usually simpler. See @ref collision_triggers.

## Filtering {#queries_filtering}

Every query takes a @ref Quanta::LayerMask "LayerMask", for the layers it tests, and a `hitTriggers` flag, for whether trigger colliders count.

@snippet queries.cpp layer_mask

## Avoiding allocations {#queries_buffers}

The All and overlap queries have two versions: one that appends to a `std::vector`, and one that writes into your own array.
The array version never allocates, which helps when you run many queries per frame.

@snippet queries.cpp buffer

## See also {#queries_see_also}

- @ref collision_and_events
- @ref Queries "Queries API"
