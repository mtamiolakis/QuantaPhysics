#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>
#include <QuantaC/qphColliders.h>

QPH_EXTERN_C_BEGIN

/** @brief How a rigidbody's contacts are found. */
typedef enum qphCollisionDetectionMode
{
	qphCollisionDetectionMode_Discrete,		///< Only at the body's current position. Cheaper, but fast bodies can pass through thin colliders.
	qphCollisionDetectionMode_Speculative	///< Creates contacts sooner based on velocity, so fast bodies don't pass through colliders.
} qphCollisionDetectionMode;

/** @brief The world axes a rigidbody can't move along or rotate around. Same layout as Quanta::MotionLocks. */
typedef struct qphMotionLocks
{
	bool linearX;
	bool linearY;
	bool linearZ;
	bool angularX;
	bool angularY;
	bool angularZ;
} qphMotionLocks;

/** @brief A rigidbody's inertia around its center of mass. Same layout as Quanta::InertiaTensor. */
typedef struct qphInertiaTensor
{
	qphVec3 inertiaTensor;			///< The moments of inertia, with the mass included.
	qphQuat inertiaTensorRotation;	///< The rotation of the inertia's axes, relative to the body.
} qphInertiaTensor;

/** @brief The settings a rigidbody is created with. Start from qphDefaultRigidbodyDescription(). */
typedef struct qphRigidbodyDescription
{
	float mass;							///< The mass. Must be positive.
	bool isKinematic;					///< Moved only by its velocity or directly, never by gravity, forces or collisions.

	bool automaticCenterOfMass;			///< If true, the center of mass is computed from the colliders and centerOfMass is ignored.
	qphVec3 centerOfMass;				///< The center of mass relative to the body's origin, when it isn't automatic.

	bool automaticInertiaTensor;		///< If true, the inertia is computed from the colliders and the mass, and inertia is ignored.
	qphInertiaTensor inertia;			///< The inertia, when it isn't automatic. Must be positive on every axis.

	uint8_t collisionDetectionMode;		///< A qphCollisionDetectionMode.

	qphVec3 linearVelocity;				///< The velocity at spawn, in world space.
	qphVec3 angularVelocity;			///< The angular velocity at spawn in radians per second, in world space.
	float linearDamping;				///< How fast the velocity fades, per second. 0 for none.
	float angularDamping;				///< How fast the angular velocity fades, per second. 0 for none.
	float gravityScale;					///< Multiplies the world's gravity for this body. 0 for no gravity.
	qphMotionLocks motionLocks;			///< The world axes the body can't move along or rotate around.
	float sleepVelocityThreshold;		///< Slower than this on average over sleepTime, the body may fall asleep.
	float sleepTime;					///< How long, in seconds, the body must stay that slow to become a sleep candidate.
} qphRigidbodyDescription;

/** @brief Gets the default description: dynamic, a mass of 1, an automatic center of mass and inertia. */
QPH_API qphRigidbodyDescription qphDefaultRigidbodyDescription(void);

/** @brief Adds a rigidbody at the pose. Give it colliders with qphWorld_AddCollider. */
QPH_API qphRigidbodyHandle qphWorld_AddRigidbody(qphWorld* world, const qphRigidbodyDescription* desc, qphPose spawnPose);

/** @brief Removes the rigidbody, with its colliders and joints. */
QPH_API void qphWorld_RemoveRigidbody(qphWorld* world, qphRigidbodyHandle body);

/** @brief Returns whether the rigidbody exists. */
QPH_API bool qphWorld_RigidbodyExists(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Gets the number of rigidbodies in the world. */
QPH_API int32_t qphWorld_GetRigidbodyCount(const qphWorld* world);

// ---- Motion type ----

/** @brief Returns whether the body is kinematic. */
QPH_API bool qphRigidbody_IsKinematic(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Makes the body kinematic or dynamic. Wakes it. */
QPH_API void qphRigidbody_SetKinematic(qphWorld* world, qphRigidbodyHandle body, bool enabled);

/** @brief Sets the velocities that move a kinematic body's origin to the target pose over the next step of dt seconds. Wakes it. */
QPH_API void qphRigidbody_MoveKinematic(qphWorld* world, qphRigidbodyHandle body, qphPose target, float dt);

// ---- Mass ----

/** @brief Gets the body's mass. */
QPH_API float qphRigidbody_GetMass(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets the body's mass. Must be positive. Wakes it. */
QPH_API void qphRigidbody_SetMass(qphWorld* world, qphRigidbodyHandle body, float mass);

/** @brief Gets the center of mass, relative to the body's origin. */
QPH_API qphVec3 qphRigidbody_GetCenterOfMass(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Gets the center of mass in world space. */
QPH_API qphVec3 qphRigidbody_GetWorldCenterOfMass(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Returns whether the center of mass is computed from the colliders. */
QPH_API bool qphRigidbody_HasAutomaticCenterOfMass(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Turns the automatic center of mass on, or off to keep the current one as custom. */
QPH_API void qphRigidbody_SetAutomaticCenterOfMass(qphWorld* world, qphRigidbodyHandle body, bool enabled);

/** @brief Sets a custom center of mass, relative to the body's origin, and turns the automatic one off. */
QPH_API void qphRigidbody_SetCenterOfMass(qphWorld* world, qphRigidbodyHandle body, qphVec3 centerOfMass);

/** @brief Gets the body's inertia around its center of mass. */
QPH_API qphInertiaTensor qphRigidbody_GetInertiaTensor(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Returns whether the inertia is computed from the colliders and the mass. */
QPH_API bool qphRigidbody_HasAutomaticInertiaTensor(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Turns the automatic inertia on, or off to keep the current one as custom. */
QPH_API void qphRigidbody_SetAutomaticInertiaTensor(qphWorld* world, qphRigidbodyHandle body, bool enabled);

/** @brief Sets a custom inertia around the center of mass and turns the automatic one off. The moments must be positive. */
QPH_API void qphRigidbody_SetInertiaTensor(qphWorld* world, qphRigidbodyHandle body, qphVec3 moments, qphQuat rotation);

// ---- Collision detection ----

/** @brief Gets how the body's contacts are found, a qphCollisionDetectionMode. */
QPH_API qphCollisionDetectionMode qphRigidbody_GetCollisionDetectionMode(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets how the body's contacts are found. */
QPH_API void qphRigidbody_SetCollisionDetectionMode(qphWorld* world, qphRigidbodyHandle body, qphCollisionDetectionMode mode);

// ---- Pose ----

/** @brief Gets the pose of the body's origin, in world space. */
QPH_API qphPose qphRigidbody_GetPose(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Teleports the body's origin to the pose, keeping its velocity. Wakes it. */
QPH_API void qphRigidbody_SetPose(qphWorld* world, qphRigidbodyHandle body, qphPose pose);

/** @brief Gets the position of the body's origin, in world space. */
QPH_API qphVec3 qphRigidbody_GetPosition(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Teleports the body's origin to the position, keeping its rotation. Wakes it. */
QPH_API void qphRigidbody_SetPosition(qphWorld* world, qphRigidbodyHandle body, qphVec3 position);

/** @brief Gets the body's rotation, in world space. */
QPH_API qphQuat qphRigidbody_GetRotation(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Rotates the body around its origin, keeping its position. Wakes it. */
QPH_API void qphRigidbody_SetRotation(qphWorld* world, qphRigidbodyHandle body, qphQuat rotation);

/** @brief Gets the pose of the body's mass frame (at the center of mass, along the inertia's axes), in world space. */
QPH_API qphPose qphRigidbody_GetMassFramePose(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Teleports the body so its mass frame is at the pose. Wakes it. */
QPH_API void qphRigidbody_SetMassFramePose(qphWorld* world, qphRigidbodyHandle body, qphPose pose);

/** @brief Gets the position of the center of mass, in world space. */
QPH_API qphVec3 qphRigidbody_GetMassFramePosition(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Teleports the body so its center of mass is at the position. Wakes it. */
QPH_API void qphRigidbody_SetMassFramePosition(qphWorld* world, qphRigidbodyHandle body, qphVec3 position);

/** @brief Gets the rotation of the body's mass frame, in world space. */
QPH_API qphQuat qphRigidbody_GetMassFrameRotation(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Rotates the body around its center of mass. Wakes it. */
QPH_API void qphRigidbody_SetMassFrameRotation(qphWorld* world, qphRigidbodyHandle body, qphQuat rotation);

// ---- Velocity ----

/** @brief Gets the velocity of the center of mass, in world space. */
QPH_API qphVec3 qphRigidbody_GetLinearVelocity(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets the velocity of the center of mass, in world space. Wakes the body. */
QPH_API void qphRigidbody_SetLinearVelocity(qphWorld* world, qphRigidbodyHandle body, qphVec3 velocity);

/** @brief Gets the angular velocity in radians per second, in world space. */
QPH_API qphVec3 qphRigidbody_GetAngularVelocity(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets the angular velocity in radians per second, in world space. Wakes the body. */
QPH_API void qphRigidbody_SetAngularVelocity(qphWorld* world, qphRigidbodyHandle body, qphVec3 angularVelocity);

/** @brief Gets the velocity of a world space point moving with the body. */
QPH_API qphVec3 qphRigidbody_GetPointVelocity(const qphWorld* world, qphRigidbodyHandle body, qphVec3 worldPoint);

/** @brief Gets the velocity of a point, given relative to the body's origin, moving with the body. */
QPH_API qphVec3 qphRigidbody_GetLocalPointVelocity(const qphWorld* world, qphRigidbodyHandle body, qphVec3 localPoint);

/** @brief Gets how fast the velocity fades, per second. */
QPH_API float qphRigidbody_GetLinearDamping(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets how fast the velocity fades, per second. 0 for none. */
QPH_API void qphRigidbody_SetLinearDamping(qphWorld* world, qphRigidbodyHandle body, float damping);

/** @brief Gets how fast the angular velocity fades, per second. */
QPH_API float qphRigidbody_GetAngularDamping(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets how fast the angular velocity fades, per second. 0 for none. */
QPH_API void qphRigidbody_SetAngularDamping(qphWorld* world, qphRigidbodyHandle body, float damping);

/** @brief Gets the multiplier of the world's gravity for this body. */
QPH_API float qphRigidbody_GetGravityScale(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets the multiplier of the world's gravity for this body. 0 for no gravity. Wakes it. */
QPH_API void qphRigidbody_SetGravityScale(qphWorld* world, qphRigidbodyHandle body, float gravityScale);

/** @brief Gets the world axes the body can't move along or rotate around. */
QPH_API qphMotionLocks qphRigidbody_GetMotionLocks(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets the world axes the body can't move along or rotate around. Wakes it. */
QPH_API void qphRigidbody_SetMotionLocks(qphWorld* world, qphRigidbodyHandle body, qphMotionLocks locks);

// ---- Sleeping ----

/** @brief Returns whether the body has been still for its sleep time. */
QPH_API bool qphRigidbody_IsSleepCandidate(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Returns whether the body is asleep. */
QPH_API bool qphRigidbody_IsSleeping(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Wakes the body, and the bodies it touches or is joined to, at the start of the next step. */
QPH_API void qphRigidbody_WakeUp(qphWorld* world, qphRigidbodyHandle body);

/** @brief Gets the speed below which the body may fall asleep. */
QPH_API float qphRigidbody_GetSleepVelocityThreshold(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets the speed below which the body may fall asleep. Wakes it. */
QPH_API void qphRigidbody_SetSleepVelocityThreshold(qphWorld* world, qphRigidbodyHandle body, float threshold);

/** @brief Gets how long, in seconds, the body must stay below the sleep speed to become a sleep candidate. */
QPH_API float qphRigidbody_GetSleepTime(const qphWorld* world, qphRigidbodyHandle body);

/** @brief Sets how long, in seconds, the body must stay below the sleep speed to become a sleep candidate. Wakes it. */
QPH_API void qphRigidbody_SetSleepTime(qphWorld* world, qphRigidbodyHandle body, float sleepTime);

// ---- Bulk ----

/** @brief A read-only list of rigidbody handles owned by the world. Same layout as Quanta::Collections::Span<RigidbodyHandle>. */
typedef struct qphRigidbodyHandleSpan
{
	const qphRigidbodyHandle* data;	///< The first handle.
	int32_t count;					///< The number of handles.
} qphRigidbodyHandleSpan;

/** @brief Gets the awake rigidbodies. Valid until the next step, or until a rigidbody is added, removed, put to sleep or woken. */
QPH_API qphRigidbodyHandleSpan qphWorld_GetActiveRigidbodies(const qphWorld* world);

/** @brief Gets the poses of the bodies' origins, in world space. */
QPH_API void qphWorld_GetRigidbodyPoses(const qphWorld* world, const qphRigidbodyHandle* bodies, int32_t count, qphPose* outPoses);

// ---- Forces ----
// Forces last for the next step and are then cleared. `wake` wakes a sleeping body; without it a sleeping body ignores the force.

/** @brief Adds a force at the center of mass, in world space. */
QPH_API void qphRigidbody_ApplyForce(qphWorld* world, qphRigidbodyHandle body, qphVec3 force, bool wake);
/** @brief Adds a force at a point in world space, which also turns the body. */
QPH_API void qphRigidbody_ApplyForceAtPoint(qphWorld* world, qphRigidbodyHandle body, qphVec3 force, qphVec3 worldPoint, bool wake);
/** @brief Adds a torque, in world space. */
QPH_API void qphRigidbody_ApplyTorque(qphWorld* world, qphRigidbodyHandle body, qphVec3 torque, bool wake);
/** @brief Gets the force added for the next step. */
QPH_API qphVec3 qphRigidbody_GetAppliedForce(const qphWorld* world, qphRigidbodyHandle body);
/** @brief Gets the torque added for the next step. */
QPH_API qphVec3 qphRigidbody_GetAppliedTorque(const qphWorld* world, qphRigidbodyHandle body);
/** @brief Changes the velocity at once by impulse / mass. */
QPH_API void qphRigidbody_ApplyLinearImpulse(qphWorld* world, qphRigidbodyHandle body, qphVec3 impulse, bool wake);
/** @brief Changes the angular velocity at once, by the inverse inertia times the impulse. */
QPH_API void qphRigidbody_ApplyAngularImpulse(qphWorld* world, qphRigidbodyHandle body, qphVec3 impulse, bool wake);
/** @brief Applies an impulse at a point in world space, changing both velocities at once. */
QPH_API void qphRigidbody_ApplyImpulseAtPoint(qphWorld* world, qphRigidbodyHandle body, qphVec3 impulse, qphVec3 worldPoint, bool wake);

/** @brief Gets the colliders attached to the body. Valid until one is added to or removed from it. */
QPH_API qphColliderHandleSpan qphRigidbody_GetAttachedColliders(const qphWorld* world, qphRigidbodyHandle body);

QPH_EXTERN_C_END
