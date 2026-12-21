#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>

QPH_EXTERN_C_BEGIN

/** @brief A read-only list of joint handles owned by the world. Same layout as Quanta::Collections::Span<JointHandle>. */
typedef struct qphJointHandleSpan
{
	const qphJointHandle* data;	///< The first handle.
	int32_t count;				///< The number of handles.
} qphJointHandleSpan;

/** @brief The kind of a joint. Same values as Quanta::JointType. */
typedef enum qphJointType
{
	qphJointType_DistanceRigidRigid,		///< A distance joint from a rigidbody to a rigidbody or the world.
	qphJointType_DistanceParticleRigid,		///< A distance joint from a particle to a rigidbody or the world.
	qphJointType_DistanceParticleParticle,	///< A distance joint between two particles.
	qphJointType_Fixed,						///< A fixed joint.
	qphJointType_Ball,						///< A ball joint.
	qphJointType_Hinge,						///< A hinge joint.
	qphJointType_Slider,					///< A slider joint.
} qphJointType;

/** @brief One side of a joint's range: a stop the joint can't move past. Same layout as Quanta::JointLimit. */
typedef struct qphJointLimit
{
	bool enabled;		///< Whether the limit acts.
	float restitution;	///< How much the joint bounces off the limit, from 0 (no bounce) to 1.
	float limit;		///< The angle in radians, or the distance, where the stop is.
	float compliance;	///< The stop's inverse stiffness. 0 is a hard stop.
} qphJointLimit;

/** @brief What a joint motor drives. Same values as Quanta::JointMotor::Mode. */
typedef enum qphJointMotorMode
{
	qphJointMotorMode_Off,		///< No motor.
	qphJointMotorMode_Velocity,	///< Drives the joint at the target speed.
	qphJointMotorMode_Position,	///< Drives the joint toward the target angle or position.
} qphJointMotorMode;

/** @brief Drives a hinge or slider joint along its axis. Same layout as Quanta::JointMotor. */
typedef struct qphJointMotor
{
	uint8_t mode;		///< A qphJointMotorMode.
	float target;		///< The target speed, or the target angle (radians) or position.
	float maxForce;		///< The most force, or torque for a hinge, the motor applies. FLT_MAX for no limit.
	float compliance;	///< Position mode: the inverse stiffness. 0 holds the target exactly.
} qphJointMotor;

/** @brief What a distance joint end is attached to. Same values as Quanta::DistanceJointEnd::Kind. */
typedef enum qphDistanceJointEndKind
{
	qphDistanceJointEndKind_World,		///< A point in the world.
	qphDistanceJointEndKind_Rigidbody,	///< A point on a rigidbody.
	qphDistanceJointEndKind_Particle,	///< A softbody particle.
} qphDistanceJointEndKind;

/** @brief One end of a distance joint. Same layout as Quanta::DistanceJointEnd. Create one with qphDistanceJointEnd_World, _Rigidbody or _Particle. */
typedef struct qphDistanceJointEnd
{
	uint8_t kind;					///< A qphDistanceJointEndKind.
	qphRigidbodyHandle rigidbody;	///< The rigidbody, for a rigidbody end.
	qphSoftbodyHandle softbody;		///< The softbody, for a particle end.
	int32_t particle;				///< The particle's index in its softbody, for a particle end.
	qphVec3 anchor;					///< The point: relative to the body's origin for a rigidbody end, in world space for a world end.
} qphDistanceJointEnd;

/** @brief Creates an end at a point in the world. */
QPH_API qphDistanceJointEnd qphDistanceJointEnd_World(qphVec3 point);
/** @brief Creates an end at a point on a rigidbody, relative to its origin. */
QPH_API qphDistanceJointEnd qphDistanceJointEnd_Rigidbody(qphRigidbodyHandle body, qphVec3 anchor);
/** @brief Creates an end at a softbody particle. */
QPH_API qphDistanceJointEnd qphDistanceJointEnd_Particle(qphSoftbodyHandle body, int32_t particleIndex);

/**
 * @brief Describes a distance joint: keeps two ends between a min and a max distance. Not both ends can be the world.
 * A body is always the main end: if end is the world, or a rigidbody joined to a particle, the ends are swapped when it's added.
 * Start from qphDefaultDistanceJointDescription().
 */
typedef struct qphDistanceJointDescription
{
	qphDistanceJointEnd end;			///< The main end.
	qphDistanceJointEnd connectedEnd;	///< The connected end.
	float minDistance;					///< The shortest distance allowed.
	float maxDistance;					///< The longest distance allowed.
	float compliance;					///< The inverse stiffness. 0 is rigid; higher values act like a spring.
	float damping;						///< Damps the motion along the joint while it holds.
	bool enableCollision;				///< Whether the ends' bodies collide with each other while joined.
	float breakForce;					///< The force above which the joint reports a break.
	float breakTorque;					///< The torque above which the joint reports a break.
} qphDistanceJointDescription;

/** @brief Describes a fixed joint: the frames are held together in position and rotation. Start from qphDefaultFixedJointDescription(). */
typedef struct qphFixedJointDescription
{
	qphRigidbodyHandle body;			///< The main body.
	qphPose anchor;						///< The main body's frame, relative to its origin.
	qphRigidbodyHandle connectedBody;	///< The connected body, or an invalid handle for the world.
	qphPose connectedAnchor;			///< The connected body's frame, relative to its origin, or in world space for the world.
	float compliance;					///< The inverse stiffness. 0 is rigid.
	float damping;						///< Damps the motion the joint forbids.
	bool enableCollision;				///< Whether the two bodies collide with each other while joined.
	float breakForce;					///< The force above which the joint reports a break.
	float breakTorque;					///< The torque above which the joint reports a break.
} qphFixedJointDescription;

/** @brief How a ball joint's swing limits about y and z combine. Same values as Quanta::BallJointDescription::SwingShape. */
typedef enum qphSwingShape
{
	qphSwingShape_Cone,		///< An elliptical cone of allowed directions.
	qphSwingShape_Pyramid,	///< A rectangle of allowed directions, with corners.
} qphSwingShape;

/**
 * @brief Describes a ball joint: the anchors stay together and the bodies turn freely about them. The limits are off by default.
 * The frames' x axis is the twist axis. Start from qphDefaultBallJointDescription().
 */
typedef struct qphBallJointDescription
{
	qphRigidbodyHandle body;			///< The main body.
	qphPose anchor;						///< The main body's frame, relative to its origin.
	qphRigidbodyHandle connectedBody;	///< The connected body, or an invalid handle for the world.
	qphPose connectedAnchor;			///< The connected body's frame, relative to its origin, or in world space for the world.
	float compliance;					///< The inverse stiffness. 0 is rigid.
	float damping;						///< Damps the anchors coming apart.
	float freeDamping;					///< Damps the bodies' relative rotation, including at the limits.
	bool enableCollision;				///< Whether the two bodies collide with each other while joined.
	float breakForce;					///< The force above which the joint reports a break.
	float breakTorque;					///< The torque above which the joint reports a break.
	uint8_t swingShape;					///< A qphSwingShape.
	qphJointLimit swingYMin;			///< The lower swing limit about y.
	qphJointLimit swingYMax;			///< The upper swing limit about y.
	qphJointLimit swingZMin;			///< The lower swing limit about z.
	qphJointLimit swingZMax;			///< The upper swing limit about z.
	qphJointLimit twistMin;				///< The lower twist limit about x.
	qphJointLimit twistMax;				///< The upper twist limit about x.
} qphBallJointDescription;

/**
 * @brief Describes a hinge joint: the bodies turn about one shared axis. The frames' x axis is the hinge axis, and their y axes mark angle 0.
 * Start from qphDefaultHingeJointDescription().
 */
typedef struct qphHingeJointDescription
{
	qphRigidbodyHandle body;			///< The main body.
	qphPose anchor;						///< The main body's frame, relative to its origin.
	qphRigidbodyHandle connectedBody;	///< The connected body, or an invalid handle for the world.
	qphPose connectedAnchor;			///< The connected body's frame, relative to its origin, or in world space for the world.
	float compliance;					///< The inverse stiffness. 0 is rigid.
	float damping;						///< Damps the anchors coming apart and rotation off the axis.
	float freeDamping;					///< Damps the turning about the axis, including at the limits.
	bool enableCollision;				///< Whether the two bodies collide with each other while joined.
	float breakForce;					///< The force above which the joint reports a break.
	float breakTorque;					///< The torque above which the joint reports a break.
	qphJointLimit minLimit;				///< The lower angle limit, in radians.
	qphJointLimit maxLimit;				///< The upper angle limit, in radians.
	qphJointMotor motor;				///< The motor that turns the joint about its axis.
} qphHingeJointDescription;

/**
 * @brief Describes a slider joint: the bodies slide along one shared axis without turning. The frames' x axis is the slide axis.
 * Start from qphDefaultSliderJointDescription().
 */
typedef struct qphSliderJointDescription
{
	qphRigidbodyHandle body;			///< The main body.
	qphPose anchor;						///< The main body's frame, relative to its origin.
	qphRigidbodyHandle connectedBody;	///< The connected body, or an invalid handle for the world.
	qphPose connectedAnchor;			///< The connected body's frame, relative to its origin, or in world space for the world.
	float compliance;					///< The inverse stiffness. 0 is rigid.
	float damping;						///< Damps sideways motion and all rotation.
	float freeDamping;					///< Damps the sliding along the axis, including at the limits.
	bool enableCollision;				///< Whether the two bodies collide with each other while joined.
	float breakForce;					///< The force above which the joint reports a break.
	float breakTorque;					///< The torque above which the joint reports a break.
	qphJointLimit minLimit;				///< The lower position limit along the axis.
	qphJointLimit maxLimit;				///< The upper position limit along the axis.
	qphJointMotor motor;				///< The motor that moves the joint along its axis.
} qphSliderJointDescription;

/** @brief Gets a rod of length 1 from an unset rigidbody end at its origin to the world origin, with the C++ defaults. */
QPH_API qphDistanceJointDescription qphDefaultDistanceJointDescription(void);
/** @brief Gets a joint from an unset body to the world, with identity frames and the C++ defaults. */
QPH_API qphFixedJointDescription qphDefaultFixedJointDescription(void);
/** @brief Gets a joint from an unset body to the world, with identity frames, no limits and the C++ defaults. */
QPH_API qphBallJointDescription qphDefaultBallJointDescription(void);
/** @brief Gets a joint from an unset body to the world, with identity frames, no limits, no motor and the C++ defaults. */
QPH_API qphHingeJointDescription qphDefaultHingeJointDescription(void);
/** @brief Gets a joint from an unset body to the world, with identity frames, no limits, no motor and the C++ defaults. */
QPH_API qphSliderJointDescription qphDefaultSliderJointDescription(void);

/** @brief Adds a distance joint. */
QPH_API qphJointHandle qphWorld_AddDistanceJoint(qphWorld* world, const qphDistanceJointDescription* desc);
/** @brief Adds a fixed joint. */
QPH_API qphJointHandle qphWorld_AddFixedJoint(qphWorld* world, const qphFixedJointDescription* desc);
/** @brief Adds a ball joint. */
QPH_API qphJointHandle qphWorld_AddBallJoint(qphWorld* world, const qphBallJointDescription* desc);
/** @brief Adds a hinge joint. */
QPH_API qphJointHandle qphWorld_AddHingeJoint(qphWorld* world, const qphHingeJointDescription* desc);
/** @brief Adds a slider joint. */
QPH_API qphJointHandle qphWorld_AddSliderJoint(qphWorld* world, const qphSliderJointDescription* desc);
/** @brief Returns whether the joint exists. */
QPH_API bool qphWorld_JointExists(const qphWorld* world, qphJointHandle joint);
/** @brief Removes the joint. */
QPH_API void qphWorld_RemoveJoint(qphWorld* world, qphJointHandle joint);
/** @brief Gets the number of joints in the world. */
QPH_API int32_t qphWorld_GetJointCount(const qphWorld* world);

/** @brief Gets the joints attached to the rigidbody. Valid until one is added or removed. */
QPH_API qphJointHandleSpan qphRigidbody_GetAttachedJoints(const qphWorld* world, qphRigidbodyHandle body);
/** @brief Gets the joints attached to the softbody. Valid until one is added or removed. */
QPH_API qphJointHandleSpan qphSoftbody_GetAttachedJoints(const qphWorld* world, qphSoftbodyHandle body);

// Each type's functions take joints of that type only. Debug builds assert on others; release builds return default values and skip setters.

// ---- Distance joint ----

/** @brief Gets the force above which the joint reports a break. */
QPH_API float qphDistanceJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the force above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphDistanceJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force);
/** @brief Gets the torque above which the joint reports a break. */
QPH_API float qphDistanceJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the torque above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphDistanceJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque);
/** @brief Gets the force the joint applied in the last step, in world space. */
QPH_API qphVec3 qphDistanceJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the torque the joint applied in the last step, in world space. */
QPH_API qphVec3 qphDistanceJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the joint's type: what its ends are attached to. */
QPH_API qphJointType qphDistanceJoint_GetType(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the main end. */
QPH_API qphDistanceJointEnd qphDistanceJoint_GetEnd(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected end. */
QPH_API qphDistanceJointEnd qphDistanceJoint_GetConnectedEnd(const qphWorld* world, qphJointHandle joint);
/** @brief Moves the main end's point: relative to its rigidbody, or in world space for the world. Particle ends ignore it. */
QPH_API void qphDistanceJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphVec3 anchor);
/** @brief Moves the connected end's point: relative to its rigidbody, or in world space for the world. Particle ends ignore it. */
QPH_API void qphDistanceJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphVec3 anchor);
/** @brief Gets the shortest distance allowed. */
QPH_API float qphDistanceJoint_GetMinDistance(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the shortest distance allowed. */
QPH_API void qphDistanceJoint_SetMinDistance(qphWorld* world, qphJointHandle joint, float distance);
/** @brief Gets the longest distance allowed. */
QPH_API float qphDistanceJoint_GetMaxDistance(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the longest distance allowed. */
QPH_API void qphDistanceJoint_SetMaxDistance(qphWorld* world, qphJointHandle joint, float distance);
/** @brief Makes the joint a rod, or a spring with compliance, of this length. */
QPH_API void qphDistanceJoint_SetLength(qphWorld* world, qphJointHandle joint, float length);
/** @brief Lets the distance move freely between min and max. A rope is (0, length). */
QPH_API void qphDistanceJoint_SetRange(qphWorld* world, qphJointHandle joint, float min, float max);
/** @brief Gets the inverse stiffness. */
QPH_API float qphDistanceJoint_GetCompliance(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the inverse stiffness. 0 is rigid; higher values act like a spring. */
QPH_API void qphDistanceJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance);
/** @brief Gets the damping along the joint. */
QPH_API float qphDistanceJoint_GetDamping(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the damping along the joint. */
QPH_API void qphDistanceJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping);
/** @brief Lets the ends' bodies collide with each other while joined, or not. */
QPH_API void qphDistanceJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled);
/** @brief Gets the current distance between the ends. */
QPH_API float qphDistanceJoint_GetDistance(const qphWorld* world, qphJointHandle joint);
/** @brief Gets how far the distance is outside the allowed range. 0 inside it. */
QPH_API float qphDistanceJoint_GetRangeError(const qphWorld* world, qphJointHandle joint);
/** @brief Returns whether the ends are at the shortest distance. */
QPH_API bool qphDistanceJoint_IsAtMinDistance(const qphWorld* world, qphJointHandle joint);
/** @brief Returns whether the ends are at the longest distance. */
QPH_API bool qphDistanceJoint_IsAtMaxDistance(const qphWorld* world, qphJointHandle joint);

// ---- Fixed joint ----

/** @brief Gets the force above which the joint reports a break. */
QPH_API float qphFixedJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the force above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphFixedJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force);
/** @brief Gets the torque above which the joint reports a break. */
QPH_API float qphFixedJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the torque above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphFixedJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque);
/** @brief Gets the force the joint applied in the last step, in world space. */
QPH_API qphVec3 qphFixedJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the torque the joint applied in the last step, in world space. */
QPH_API qphVec3 qphFixedJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the main body. */
QPH_API qphRigidbodyHandle qphFixedJoint_GetBody(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected body, or an invalid handle for the world. */
QPH_API qphRigidbodyHandle qphFixedJoint_GetConnectedBody(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the main body's frame, relative to its origin. */
QPH_API qphPose qphFixedJoint_GetAnchor(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected body's frame, relative to its origin, or in world space for the world. */
QPH_API qphPose qphFixedJoint_GetConnectedAnchor(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the main body's frame, relative to its origin. */
QPH_API void qphFixedJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor);
/** @brief Sets the connected body's frame, relative to its origin, or in world space for the world. */
QPH_API void qphFixedJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor);
/** @brief Gets the inverse stiffness. */
QPH_API float qphFixedJoint_GetCompliance(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the inverse stiffness. 0 is rigid. */
QPH_API void qphFixedJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance);
/** @brief Gets the damping of the motion the joint forbids. */
QPH_API float qphFixedJoint_GetDamping(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the damping of the motion the joint forbids. */
QPH_API void qphFixedJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping);
/** @brief Lets the two bodies collide with each other while joined, or not. */
QPH_API void qphFixedJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled);
/** @brief Gets the connected frame's rotation relative to the main frame. */
QPH_API qphQuat qphFixedJoint_GetRelativeRotation(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the distance between the anchors. */
QPH_API float qphFixedJoint_GetSeparation(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the angle between the frames, in radians. */
QPH_API float qphFixedJoint_GetRotationError(const qphWorld* world, qphJointHandle joint);

// ---- Ball joint ----

/** @brief Gets the force above which the joint reports a break. */
QPH_API float qphBallJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the force above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphBallJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force);
/** @brief Gets the torque above which the joint reports a break. */
QPH_API float qphBallJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the torque above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphBallJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque);
/** @brief Gets the force the joint applied in the last step, in world space. */
QPH_API qphVec3 qphBallJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the torque the joint applied in the last step, in world space. */
QPH_API qphVec3 qphBallJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the main body. */
QPH_API qphRigidbodyHandle qphBallJoint_GetBody(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected body, or an invalid handle for the world. */
QPH_API qphRigidbodyHandle qphBallJoint_GetConnectedBody(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the main body's frame, relative to its origin. */
QPH_API qphPose qphBallJoint_GetAnchor(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected body's frame, relative to its origin, or in world space for the world. */
QPH_API qphPose qphBallJoint_GetConnectedAnchor(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the main body's frame, relative to its origin. */
QPH_API void qphBallJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor);
/** @brief Sets the connected body's frame, relative to its origin, or in world space for the world. */
QPH_API void qphBallJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor);
/** @brief Gets the inverse stiffness. */
QPH_API float qphBallJoint_GetCompliance(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the inverse stiffness. 0 is rigid. */
QPH_API void qphBallJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance);
/** @brief Gets the damping of the motion the joint forbids. */
QPH_API float qphBallJoint_GetDamping(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the damping of the motion the joint forbids. */
QPH_API void qphBallJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping);
/** @brief Lets the two bodies collide with each other while joined, or not. */
QPH_API void qphBallJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled);
/** @brief Gets the damping of the free motion, including at the limits. */
QPH_API float qphBallJoint_GetFreeDamping(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the damping of the free motion, including at the limits. */
QPH_API void qphBallJoint_SetFreeDamping(qphWorld* world, qphJointHandle joint, float damping);
/** @brief Gets how the swing limits combine. */
QPH_API qphSwingShape qphBallJoint_GetSwingShape(const qphWorld* world, qphJointHandle joint);
/** @brief Sets how the swing limits combine. */
QPH_API void qphBallJoint_SetSwingShape(qphWorld* world, qphJointHandle joint, qphSwingShape shape);
/** @brief Limits the swing to a round cone. */
QPH_API void qphBallJoint_SetSwingLimit(qphWorld* world, qphJointHandle joint, float halfAngle, float compliance, float restitution);
/** @brief Limits the swing with separate bounds about y and z. */
QPH_API void qphBallJoint_SetSwingLimits(qphWorld* world, qphJointHandle joint, float yMin, float yMax, float zMin, float zMax, float compliance, float restitution);
/** @brief Removes the swing limits. */
QPH_API void qphBallJoint_DisableSwingLimits(qphWorld* world, qphJointHandle joint);
/** @brief Gets the lower swing limit about y. */
QPH_API qphJointLimit qphBallJoint_GetMinSwingY(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the lower swing limit about y. */
QPH_API void qphBallJoint_SetMinSwingY(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Gets the upper swing limit about y. */
QPH_API qphJointLimit qphBallJoint_GetMaxSwingY(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the upper swing limit about y. */
QPH_API void qphBallJoint_SetMaxSwingY(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Gets the lower swing limit about z. */
QPH_API qphJointLimit qphBallJoint_GetMinSwingZ(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the lower swing limit about z. */
QPH_API void qphBallJoint_SetMinSwingZ(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Gets the upper swing limit about z. */
QPH_API qphJointLimit qphBallJoint_GetMaxSwingZ(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the upper swing limit about z. */
QPH_API void qphBallJoint_SetMaxSwingZ(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Limits the twist about the x axis. */
QPH_API void qphBallJoint_SetTwistLimit(qphWorld* world, qphJointHandle joint, float min, float max, float compliance, float restitution);
/** @brief Removes the twist limit. */
QPH_API void qphBallJoint_DisableTwistLimit(qphWorld* world, qphJointHandle joint);
/** @brief Gets the lower twist limit. */
QPH_API qphJointLimit qphBallJoint_GetMinTwist(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the lower twist limit. */
QPH_API void qphBallJoint_SetMinTwist(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Gets the upper twist limit. */
QPH_API qphJointLimit qphBallJoint_GetMaxTwist(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the upper twist limit. */
QPH_API void qphBallJoint_SetMaxTwist(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Gets the connected frame's rotation relative to the main frame. */
QPH_API qphQuat qphBallJoint_GetRelativeRotation(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the twist about the x axis, in radians. */
QPH_API float qphBallJoint_GetTwistAngle(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the swing about y and z, in radians, in y and z. */
QPH_API qphVec3 qphBallJoint_GetSwingAngles(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the total swing of the x axis, in radians. */
QPH_API float qphBallJoint_GetSwingAngle(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected body's angular velocity relative to the main body, in world space. */
QPH_API qphVec3 qphBallJoint_GetRelativeAngularVelocity(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the distance between the anchors. */
QPH_API float qphBallJoint_GetSeparation(const qphWorld* world, qphJointHandle joint);
/** @brief Returns whether the joint is at a swing limit. */
QPH_API bool qphBallJoint_IsAtSwingLimit(const qphWorld* world, qphJointHandle joint);
/** @brief Returns whether the joint is at a twist limit. */
QPH_API bool qphBallJoint_IsAtTwistLimit(const qphWorld* world, qphJointHandle joint);

// ---- Hinge joint ----

/** @brief Gets the force above which the joint reports a break. */
QPH_API float qphHingeJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the force above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphHingeJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force);
/** @brief Gets the torque above which the joint reports a break. */
QPH_API float qphHingeJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the torque above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphHingeJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque);
/** @brief Gets the force the joint applied in the last step, in world space. */
QPH_API qphVec3 qphHingeJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the torque the joint applied in the last step, in world space. */
QPH_API qphVec3 qphHingeJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the main body. */
QPH_API qphRigidbodyHandle qphHingeJoint_GetBody(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected body, or an invalid handle for the world. */
QPH_API qphRigidbodyHandle qphHingeJoint_GetConnectedBody(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the main body's frame, relative to its origin. */
QPH_API qphPose qphHingeJoint_GetAnchor(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected body's frame, relative to its origin, or in world space for the world. */
QPH_API qphPose qphHingeJoint_GetConnectedAnchor(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the main body's frame, relative to its origin. */
QPH_API void qphHingeJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor);
/** @brief Sets the connected body's frame, relative to its origin, or in world space for the world. */
QPH_API void qphHingeJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor);
/** @brief Gets the inverse stiffness. */
QPH_API float qphHingeJoint_GetCompliance(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the inverse stiffness. 0 is rigid. */
QPH_API void qphHingeJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance);
/** @brief Gets the damping of the motion the joint forbids. */
QPH_API float qphHingeJoint_GetDamping(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the damping of the motion the joint forbids. */
QPH_API void qphHingeJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping);
/** @brief Lets the two bodies collide with each other while joined, or not. */
QPH_API void qphHingeJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled);
/** @brief Gets the damping of the free motion, including at the limits. */
QPH_API float qphHingeJoint_GetFreeDamping(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the damping of the free motion, including at the limits. */
QPH_API void qphHingeJoint_SetFreeDamping(qphWorld* world, qphJointHandle joint, float damping);
/** @brief Limits the angle about the axis, in radians. Compliance 0 is a hard stop; restitution is from 0 (no bounce) to 1. */
QPH_API void qphHingeJoint_SetLimits(qphWorld* world, qphJointHandle joint, float min, float max, float compliance, float restitution);
/** @brief Removes both limits. */
QPH_API void qphHingeJoint_DisableLimits(qphWorld* world, qphJointHandle joint);
/** @brief Gets the lower limit. */
QPH_API qphJointLimit qphHingeJoint_GetMinLimit(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the lower limit. */
QPH_API void qphHingeJoint_SetMinLimit(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Gets the upper limit. */
QPH_API qphJointLimit qphHingeJoint_GetMaxLimit(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the upper limit. */
QPH_API void qphHingeJoint_SetMaxLimit(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Gets the motor. */
QPH_API qphJointMotor qphHingeJoint_GetMotor(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the motor. */
QPH_API void qphHingeJoint_SetMotor(qphWorld* world, qphJointHandle joint, qphJointMotor motor);
/** @brief Drives the joint at a constant speed. maxForce is a torque for a hinge; FLT_MAX for no limit. */
QPH_API void qphHingeJoint_SetMotorVelocity(qphWorld* world, qphJointHandle joint, float speed, float maxForce);
/** @brief Drives the joint toward a target. maxForce is a torque for a hinge; compliance 0 holds the target exactly. */
QPH_API void qphHingeJoint_SetMotorPosition(qphWorld* world, qphJointHandle joint, float target, float maxForce, float compliance);
/** @brief Turns the motor off. */
QPH_API void qphHingeJoint_DisableMotor(qphWorld* world, qphJointHandle joint);
/** @brief Returns whether the joint is at its lower limit. */
QPH_API bool qphHingeJoint_IsAtMinLimit(const qphWorld* world, qphJointHandle joint);
/** @brief Returns whether the joint is at its upper limit. */
QPH_API bool qphHingeJoint_IsAtMaxLimit(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the angle about the axis, in radians. */
QPH_API float qphHingeJoint_GetAngle(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the turning speed about the axis, in radians per second. */
QPH_API float qphHingeJoint_GetAngularVelocity(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the distance between the anchors. */
QPH_API float qphHingeJoint_GetSeparation(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the angle between the two frames' axes, in radians. */
QPH_API float qphHingeJoint_GetAxisMisalignment(const qphWorld* world, qphJointHandle joint);

// ---- Slider joint ----

/** @brief Gets the force above which the joint reports a break. */
QPH_API float qphSliderJoint_GetBreakForce(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the force above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphSliderJoint_SetBreakForce(qphWorld* world, qphJointHandle joint, float force);
/** @brief Gets the torque above which the joint reports a break. */
QPH_API float qphSliderJoint_GetBreakTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the torque above which the joint reports a break. FLT_MAX never breaks. */
QPH_API void qphSliderJoint_SetBreakTorque(qphWorld* world, qphJointHandle joint, float torque);
/** @brief Gets the force the joint applied in the last step, in world space. */
QPH_API qphVec3 qphSliderJoint_GetReactionForce(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the torque the joint applied in the last step, in world space. */
QPH_API qphVec3 qphSliderJoint_GetReactionTorque(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the main body. */
QPH_API qphRigidbodyHandle qphSliderJoint_GetBody(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected body, or an invalid handle for the world. */
QPH_API qphRigidbodyHandle qphSliderJoint_GetConnectedBody(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the main body's frame, relative to its origin. */
QPH_API qphPose qphSliderJoint_GetAnchor(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the connected body's frame, relative to its origin, or in world space for the world. */
QPH_API qphPose qphSliderJoint_GetConnectedAnchor(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the main body's frame, relative to its origin. */
QPH_API void qphSliderJoint_SetAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor);
/** @brief Sets the connected body's frame, relative to its origin, or in world space for the world. */
QPH_API void qphSliderJoint_SetConnectedAnchor(qphWorld* world, qphJointHandle joint, qphPose anchor);
/** @brief Gets the inverse stiffness. */
QPH_API float qphSliderJoint_GetCompliance(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the inverse stiffness. 0 is rigid. */
QPH_API void qphSliderJoint_SetCompliance(qphWorld* world, qphJointHandle joint, float compliance);
/** @brief Gets the damping of the motion the joint forbids. */
QPH_API float qphSliderJoint_GetDamping(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the damping of the motion the joint forbids. */
QPH_API void qphSliderJoint_SetDamping(qphWorld* world, qphJointHandle joint, float damping);
/** @brief Lets the two bodies collide with each other while joined, or not. */
QPH_API void qphSliderJoint_SetCollisionEnabled(qphWorld* world, qphJointHandle joint, bool enabled);
/** @brief Gets the damping of the free motion, including at the limits. */
QPH_API float qphSliderJoint_GetFreeDamping(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the damping of the free motion, including at the limits. */
QPH_API void qphSliderJoint_SetFreeDamping(qphWorld* world, qphJointHandle joint, float damping);
/** @brief Limits the position along the axis. Compliance 0 is a hard stop; restitution is from 0 (no bounce) to 1. */
QPH_API void qphSliderJoint_SetLimits(qphWorld* world, qphJointHandle joint, float min, float max, float compliance, float restitution);
/** @brief Removes both limits. */
QPH_API void qphSliderJoint_DisableLimits(qphWorld* world, qphJointHandle joint);
/** @brief Gets the lower limit. */
QPH_API qphJointLimit qphSliderJoint_GetMinLimit(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the lower limit. */
QPH_API void qphSliderJoint_SetMinLimit(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Gets the upper limit. */
QPH_API qphJointLimit qphSliderJoint_GetMaxLimit(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the upper limit. */
QPH_API void qphSliderJoint_SetMaxLimit(qphWorld* world, qphJointHandle joint, qphJointLimit limit);
/** @brief Gets the motor. */
QPH_API qphJointMotor qphSliderJoint_GetMotor(const qphWorld* world, qphJointHandle joint);
/** @brief Sets the motor. */
QPH_API void qphSliderJoint_SetMotor(qphWorld* world, qphJointHandle joint, qphJointMotor motor);
/** @brief Drives the joint at a constant speed. maxForce is a torque for a hinge; FLT_MAX for no limit. */
QPH_API void qphSliderJoint_SetMotorVelocity(qphWorld* world, qphJointHandle joint, float speed, float maxForce);
/** @brief Drives the joint toward a target. maxForce is a torque for a hinge; compliance 0 holds the target exactly. */
QPH_API void qphSliderJoint_SetMotorPosition(qphWorld* world, qphJointHandle joint, float target, float maxForce, float compliance);
/** @brief Turns the motor off. */
QPH_API void qphSliderJoint_DisableMotor(qphWorld* world, qphJointHandle joint);
/** @brief Returns whether the joint is at its lower limit. */
QPH_API bool qphSliderJoint_IsAtMinLimit(const qphWorld* world, qphJointHandle joint);
/** @brief Returns whether the joint is at its upper limit. */
QPH_API bool qphSliderJoint_IsAtMaxLimit(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the position along the axis. */
QPH_API float qphSliderJoint_GetPosition(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the speed along the axis. */
QPH_API float qphSliderJoint_GetVelocity(const qphWorld* world, qphJointHandle joint);
/** @brief Gets how far the anchors are apart across the axis. */
QPH_API float qphSliderJoint_GetSidewaysError(const qphWorld* world, qphJointHandle joint);
/** @brief Gets the angle between the frames, in radians. */
QPH_API float qphSliderJoint_GetRotationError(const qphWorld* world, qphJointHandle joint);

QPH_EXTERN_C_END
