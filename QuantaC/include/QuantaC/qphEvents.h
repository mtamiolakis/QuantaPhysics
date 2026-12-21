#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>
#include <QuantaC/qphColliders.h>

QPH_EXTERN_C_BEGIN

// The event lists are the world's own, valid until the next step.

// ---- Contacts ----

/** @brief Two colliders started touching. Same layout as Quanta::ContactBeginEvent. */
typedef struct qphContactBeginEvent
{
	const void* world;				///< Internal: the world the event came from.
	qphColliderHandle colliderA;	///< The collider with the lower handle.
	qphColliderHandle colliderB;	///< The collider with the higher handle.
} qphContactBeginEvent;

/** @brief Two colliders stopped touching. Same layout as Quanta::ContactEndEvent. */
typedef struct qphContactEndEvent
{
	qphColliderHandle colliderA;	///< The collider with the lower handle.
	qphColliderHandle colliderB;	///< The collider with the higher handle.
} qphContactEndEvent;

/** @brief A read-only list of contact begin events. */
typedef struct qphContactBeginEventSpan
{
	const qphContactBeginEvent* data;	///< The first event.
	int32_t count;						///< The number of events.
} qphContactBeginEventSpan;

/** @brief A read-only list of contact end events. */
typedef struct qphContactEndEventSpan
{
	const qphContactEndEvent* data;	///< The first event.
	int32_t count;					///< The number of events.
} qphContactEndEventSpan;

/** @brief The contact events of the last step. Only colliders with contact events enabled report them. */
typedef struct qphContactEvents
{
	qphContactBeginEventSpan begin;	///< The pairs that started touching.
	qphContactEndEventSpan end;		///< The pairs that stopped touching.
} qphContactEvents;

/** @brief The part of a collider that touched. Same layout as Quanta::ContactFeature. */
typedef struct qphContactFeature
{
	uint8_t feature;		///< A qphShapeFeature.
	int32_t index;			///< The shape's own triangle, particle or segment index. -1 for a convex shape.
	qphVec3 barycentric;	///< Where on the element: (1, 0, 0) for a particle, (1 - t, t, 0) for a segment.
} qphContactFeature;

/** @brief A contact point between two colliders. Same layout as Quanta::ContactPointInfo. */
typedef struct qphContactPointInfo
{
	qphVec3 position;				///< The contact point, in world space.
	qphVec3 normal;					///< The contact normal, from collider A towards collider B.
	float separation;				///< The distance between the surfaces along the normal. Negative when they overlap.
	float normalImpulse;			///< The impulse that pushed the surfaces apart during the last step. Divide by the step time for a force.
	qphContactFeature featureA;		///< The part of collider A that touched.
	qphContactFeature featureB;		///< The part of collider B that touched.
} qphContactPointInfo;

/** @brief Gets the contact events of the last step. */
QPH_API qphContactEvents qphWorld_GetContactEvents(const qphWorld* world);
/** @brief Gets how many contact points the event's pair has now. */
QPH_API int32_t qphContactBeginEvent_GetContactPointCount(const qphContactBeginEvent* event);
/** @brief Writes the event's pair's current contact points. Returns how many were written. */
QPH_API int32_t qphContactBeginEvent_GetContactPoints(const qphContactBeginEvent* event, qphContactPointInfo* outPoints, int32_t capacity);
/** @brief Gets how many contact points two colliders have now. 0 if they aren't touching. */
QPH_API int32_t qphWorld_GetContactPointCount(const qphWorld* world, qphColliderHandle a, qphColliderHandle b);
/** @brief Writes the current contact points of two colliders, with the normal from a towards b. Returns how many were written. */
QPH_API int32_t qphWorld_GetContactPoints(const qphWorld* world, qphColliderHandle a, qphColliderHandle b, qphContactPointInfo* outPoints, int32_t capacity);

// ---- Triggers ----

/** @brief A collider entered a trigger. Same layout as Quanta::TriggerBeginEvent. */
typedef struct qphTriggerBeginEvent
{
	void* world;				///< Internal: the world the event came from.
	qphColliderHandle trigger;	///< The trigger.
	qphColliderHandle visitor;	///< The collider that entered it.
} qphTriggerBeginEvent;

/** @brief A collider left a trigger. Same layout as Quanta::TriggerEndEvent. */
typedef struct qphTriggerEndEvent
{
	qphColliderHandle trigger;	///< The trigger.
	qphColliderHandle visitor;	///< The collider that left it.
} qphTriggerEndEvent;

/** @brief A read-only list of trigger begin events. */
typedef struct qphTriggerBeginEventSpan
{
	const qphTriggerBeginEvent* data;	///< The first event.
	int32_t count;						///< The number of events.
} qphTriggerBeginEventSpan;

/** @brief A read-only list of trigger end events. */
typedef struct qphTriggerEndEventSpan
{
	const qphTriggerEndEvent* data;	///< The first event.
	int32_t count;					///< The number of events.
} qphTriggerEndEventSpan;

/** @brief The trigger events of the last step. */
typedef struct qphTriggerEvents
{
	qphTriggerBeginEventSpan begin;	///< The colliders that entered a trigger.
	qphTriggerEndEventSpan end;		///< The colliders that left a trigger.
} qphTriggerEvents;

/** @brief A softbody element inside a trigger. Same layout as Quanta::TriggerElement. */
typedef struct qphTriggerElement
{
	uint8_t feature;	///< A qphShapeFeature: SoftParticle, SoftSegment or SoftTriangle.
	int32_t index;		///< The element's index in the visitor's shape.
} qphTriggerElement;

/** @brief Gets the trigger events of the last step. */
QPH_API qphTriggerEvents qphWorld_GetTriggerEvents(const qphWorld* world);
/** @brief Gets how many of the visitor's softbody elements are inside the trigger now. 0 for a rigid visitor. */
QPH_API int32_t qphTriggerBeginEvent_GetElementCount(const qphTriggerBeginEvent* event);
/** @brief Writes the visitor's softbody elements inside the trigger now. Returns how many were written. */
QPH_API int32_t qphTriggerBeginEvent_GetElements(const qphTriggerBeginEvent* event, qphTriggerElement* outElements, int32_t capacity);
/** @brief Gets the colliders inside the trigger now. Valid until the next step. */
QPH_API qphColliderHandleSpan qphWorld_GetTriggerOverlaps(const qphWorld* world, qphColliderHandle trigger);
/** @brief Gets how many of the visitor's softbody elements are inside the trigger now. */
QPH_API int32_t qphWorld_GetTriggerElementCount(qphWorld* world, qphColliderHandle trigger, qphColliderHandle visitor);
/** @brief Writes the visitor's softbody elements inside the trigger now. Returns how many were written. */
QPH_API int32_t qphWorld_GetTriggerElements(qphWorld* world, qphColliderHandle trigger, qphColliderHandle visitor, qphTriggerElement* outElements, int32_t capacity);

// ---- Joints ----

/** @brief A joint went over its break force or torque. The joint isn't removed. Same layout as Quanta::JointBreakEvent. */
typedef struct qphJointBreakEvent
{
	qphJointHandle joint;	///< The joint that broke.
} qphJointBreakEvent;

/** @brief A read-only list of joint break events. */
typedef struct qphJointBreakEventSpan
{
	const qphJointBreakEvent* data;	///< The first event.
	int32_t count;					///< The number of events.
} qphJointBreakEventSpan;

/** @brief The joint events of the last step. */
typedef struct qphJointEvents
{
	qphJointBreakEventSpan breaks;	///< The joints that broke.
} qphJointEvents;

/** @brief Gets the joint events of the last step. */
QPH_API qphJointEvents qphWorld_GetJointEvents(const qphWorld* world);

QPH_EXTERN_C_END
