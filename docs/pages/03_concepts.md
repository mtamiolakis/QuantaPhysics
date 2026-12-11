# Core Concepts {#concepts}

[TOC]

## Rigidbody

A rigidbody is a body in which any two points remain the same distance apart no matter what. 
It's essentially an infinitely hard and incompressible object.
It's used for hard objects like crates, barrels, ragdoll limbs, etc.

## Softbody

A softbody is a body that can change in shape and in volume when compressed.
It's used for objects like jellies, soft balls, etc.

In %Quanta softbodies are modelled as sets of particles which are connected together using constraints.
Combining constraint types gives different results, like ropes, rods, cloth or volumetric softbodies.
Builder classes are provided to help you create the most common softbody types (ropes and rods, cloth and volumetric softbodies).

## Joint

Joints connect bodies together or bodies with the world.
For example a distance joint connects two bodies and tries to keep them a given distance apart.
Joints can have motors for driving them and limits for constraining movement more.

## Shape

A shape is geometry: a box, a sphere, a heightfield, etc.
Shapes have no position; they only describe geometry.
Shapes are used for defining colliders, doing overlap queries and more.
In %Quanta there are 3 types of shapes:
- Convex: Box, Sphere, Capsule and ConvexHull
- NonConvex: TriangleMesh and Heightfield
- Dynamic Shapes (used by soft objects): SoftbodyParticles, SoftbodySegments and SoftbodyTriangles

## Collider

A collider generates contacts or trigger information.
Colliders can be either static, or attached to a soft or a rigid body.
Collision geometry comes from a shape, placed in the world or on the body it's attached to.
Trigger colliders can be used to generate events for objects entering/exiting them.

## ForceField

A force field is a region in which a force or effect is applied to bodies that are inside of it. 
For example a wind area or a water mass like a pool.

## Events

%Quanta outputs various events at the end of a time step, so you can react to changes
in the simulation. The events provided are:
- Contact begin/end events, for contacts that occurred or ended.
- Trigger begin/End events, for bodies that entered/exited the trigger colliders.
- Joint events, for joints that exceeded their break threshold.

## Descriptions, Handles and Refs

%Quanta internally uses a data-oriented design in order to take advantage of SIMD and multi-threading. 
To do so, and hide the complexity of that layout from you, %Quanta uses 3 main concepts for
creating, accessing and modifying physics world objects like bodies, joints, colliders, etc. These are:

1. Descriptions: A description is a plain struct, like @ref Quanta::RigidbodyDescription "RigidbodyDescription" and is used to describe an object that is about to be added to the @ref Quanta::PhysicsWorld "PhysicsWorld".
2. Handles: When adding an object to the @ref Quanta::PhysicsWorld "PhysicsWorld" with an `Add...` function, the world returns a Handle. Think of it as an index to the world's internal memory. The handles can then be used to access/modify (through Refs) or remove the object from the world. After an object is removed, its handle may be reused by a new one.
3. Refs: These are classes that provide getters and setters for the values and properties of an internal object. Refs can be generated from the `Get...Ref` functions the @ref Quanta::PhysicsWorld "PhysicsWorld" provides.

An example of how all these work is shown below:

```cpp
const RigidbodyHandle body = world.AddRigidbody(RigidbodyDescription::Dynamic(2.0f), spawnPose);

RigidbodyRef ref = world.GetRigidbodyRef(body);
ref.SetLinearVelocity(Math::Vector3(0.0f, 5.0f, 0.0f));
```

## Solver

The solver is responsible for advancing the simulation forward. It takes as input all the bodies, joints, contacts
and softbody constraints, and computes the bodies' new positions and velocities.

%Quanta uses an XPBD (Extended Position Based Dynamics) solver.

Rigidbodies, softbodies, joints and contacts are solved together, so they all affect each other.
More substeps (@ref Quanta::PhysicsWorldOptions::solverSubsteps "PhysicsWorldOptions::solverSubsteps") make stacks, joints and softbodies stiffer and more stable, at a higher cost.
The work is split across worker threads, so large scenes use all your CPU cores.

## PhysicsWorld

The @ref Quanta::PhysicsWorld "PhysicsWorld" class is the main part of the engine. It stores all the simulation data, like bodies, shapes,
colliders, joints, materials and force fields, and it's where everything is created, changed and removed.

The world advances the simulation with @ref Quanta::PhysicsWorld::TimeStep "TimeStep", answers queries like raycasts and overlap tests,
and reports the events of the last step.


## Time Stepping

@ref Quanta::PhysicsWorld::TimeStep "PhysicsWorld::TimeStep" advances the world by a fixed time, split into substeps. More substeps make stacks and joints
stiffer, at a higher cost.

## Units

%Quanta works with SI units (meters, kilograms and seconds). 
Angles are in radians unless stated otherwise.

%Quanta is tuned to work best with objects from about 0.1 to 10 meters in size. Other sizes work, but may need tuning.