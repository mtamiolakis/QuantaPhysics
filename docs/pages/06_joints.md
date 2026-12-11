# Joints {#joints}

[TOC]

This page shows how to connect bodies with joints, limit and drive them, and make them breakable.
For what a joint is, see @ref concepts.

## Joint types {#joints_types}

- **Distance** (@ref Quanta::DistanceJointDescription "DistanceJointDescription"): keeps two points between a min and a max distance.
  Use it for rods, chains and springs. It can also connect softbody particles.
- **Fixed** (@ref Quanta::FixedJointDescription "FixedJointDescription"): glues two bodies together, locking their relative position and rotation.
- **Ball** (@ref Quanta::BallJointDescription "BallJointDescription"): keeps two points together and lets the bodies turn freely about them, like a shoulder.
- **Hinge** (@ref Quanta::HingeJointDescription "HingeJointDescription"): lets the bodies turn about one shared axis, like a door.
- **Slider** (@ref Quanta::SliderJointDescription "SliderJointDescription"): lets the bodies slide along one shared axis without turning, like a drawer.

Each type has its own `Add...Joint` and `Get...JointRef` function on the @ref Quanta::PhysicsWorld "PhysicsWorld",
for example @ref Quanta::PhysicsWorld::AddHingeJoint "AddHingeJoint" and @ref Quanta::PhysicsWorld::GetHingeJointRef "GetHingeJointRef".

## Creating a joint {#joints_create}

A joint connects a body to another body, or the world. Each side has an anchor: a pose relative to its body's origin,
or in world space for the world side. The joint keeps the two anchors together in the way its type specifies.

@snippet joints.cpp hinge

For hinge, slider and ball joints, the anchors' x axis is the joint's axis: the hinge's turning axis, the slider's sliding axis,
or the ball's twist axis.

### Stiffness and damping {#joints_stiffness}

Every joint takes a compliance, which is the inverse of stiffness: 0 holds the bodies exactly, while higher values let them stretch.
`damping` slows down that stretching, and `freeDamping` slows down the motion the joint allows, like a door that closes slowly.

### Collision between joined bodies {#joints_collision}

By default collision between the two jointed bodies is disabled. This is done to prevent overlapping colliders at the joint to
fight the joint and introduce instabilities.
If the two bodies' colliders are configured so that they don't overlap, you may use `enableCollision` to make them collide.

## Limits {#joints_limits}

Limits stop a joint from moving past a range, like a door that only opens 90 degrees. 
Each limit's softness and restitution(bounciness) can be configured.
- Hinge: @ref Quanta::HingeJointDescription::SetLimits "SetLimits", in radians.
- Slider: @ref Quanta::SliderJointDescription::SetLimits "SetLimits", in meters.
- Ball: @ref Quanta::BallJointDescription::SetSwingLimit "SetSwingLimit" for a cone,
  @ref Quanta::BallJointDescription::SetSwingLimits "SetSwingLimits" for separate bounds in each direction, and
  @ref Quanta::BallJointDescription::SetTwistLimit "SetTwistLimit".
- Distance: @ref Quanta::DistanceJointDescription::SetRange "SetRange". A rope may be `SetRange(0, length)`.

@snippet joints.cpp limits

## Motors {#joints_motors}

Hinge and slider joints have a motor that drives them along their axis.
- **Velocity** (`SetMotorVelocity`): turns or slides at a constant speed, like a wheel or a conveyor.
- **Position** (`SetMotorPosition`): moves toward a target angle or position, like a servo. With a compliance > 0 it acts like a spring.

A motor's max force (max torque for a hinge) limits the maximum push, so a weak motor gives way under load.

@snippet joints.cpp motor

## Changing joints at runtime {#joints_runtime}

Each joint type has a ref, like @ref Quanta::HingeJointRef "HingeJointRef", for changing its settings and reading its state, like
@ref Quanta::HingeJointRef::GetAngle "GetAngle". Every ref can read the force and torque the joint applied in the last step,
with @ref Quanta::JointRefBase::GetReactionForce "GetReactionForce" and @ref Quanta::JointRefBase::GetReactionTorque "GetReactionTorque".

@snippet joints.cpp runtime

## Breakable joints {#joints_breaking}

Set `breakForce` and `breakTorque` to make a joint report a break when it's pulled or twisted too hard.

@snippet joints.cpp breakable

To allow the user to access the joint properties, %Quanta does not immediately destroy the joint when their breakForce/Torque is exceeded.
It just produces a joint break event and lets the user handle joint removal with
@ref Quanta::PhysicsWorld::RemoveJoint "PhysicsWorld::RemoveJoint", or play a sound, spawn debris, and so on.

@snippet joints.cpp events

## Removing a joint {#joints_remove}

@ref Quanta::PhysicsWorld::RemoveJoint "PhysicsWorld::RemoveJoint" removes the joint and wakes its bodies.
Removing a body also removes its joints. After removal, the handle may be reused by a new joint.

## See also {#joints_see_also}

- @ref concepts
- @ref rigidbodies
- @ref softbodies
- @ref Joints "Joints API"