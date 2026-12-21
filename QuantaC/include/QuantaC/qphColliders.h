#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>

QPH_EXTERN_C_BEGIN

/** @brief A set of collision layers: bit n is set when layer n is in the mask. { 0xFFFFFFFF } holds every layer. Same layout as Quanta::LayerMask. */
typedef struct qphLayerMask { uint32_t value; } qphLayerMask;

/** @brief The settings a collider is created with. Start from qphDefaultColliderDescription(). */
typedef struct qphColliderDescription
{
	qphRigidbodyHandle rigidbody;				///< The rigidbody the collider is attached to, or QPH_INVALID_HANDLE.
	qphSoftbodyHandle softbody;					///< The softbody the collider is attached to, or QPH_INVALID_HANDLE. Set at most one of rigidbody and softbody: neither makes a static collider.
	qphShapeHandle shape;						///< The collider's shape.
	qphPose pose;								///< Where the collider is: in world space for a static collider, relative to its rigidbody otherwise. Ignored for a softbody.
	qphSurfaceMaterialHandle surfaceMaterial;	///< The surface material. 0 is the default material.
	int32_t layer;								///< The collision layer, from 0 to 31.
	bool isTrigger;								///< If true, it reports trigger events instead of colliding.
	bool enableContactEvents;					///< If true, its contacts report begin and end events.
} qphColliderDescription;

/** @brief Gets a static description with no shape, an identity pose, the default material, layer 0, solid and without contact events. */
QPH_API qphColliderDescription qphDefaultColliderDescription(void);

/** @brief Adds a collider. Without an owner it's static, fixed in the world. */
QPH_API qphColliderHandle qphWorld_AddCollider(qphWorld* world, const qphColliderDescription* desc);

/** @brief Returns whether the collider exists. */
QPH_API bool qphWorld_ColliderExists(const qphWorld* world, qphColliderHandle collider);

/** @brief Removes the collider. Its shape isn't removed. */
QPH_API void qphWorld_RemoveCollider(qphWorld* world, qphColliderHandle collider);

/** @brief A read-only list of collider handles owned by the world. Same layout as Quanta::Collections::Span<ColliderHandle>. */
typedef struct qphColliderHandleSpan
{
	const qphColliderHandle* data;	///< The first handle.
	int32_t count;					///< The number of handles.
} qphColliderHandleSpan;

/** @brief Makes two colliders pass through each other, or collide again. */
QPH_API void qphWorld_IgnoreCollision(qphWorld* world, qphColliderHandle a, qphColliderHandle b, bool ignore);

/** @brief What a collider is attached to. Same values as Quanta::OwnerType. */
typedef enum qphOwnerType
{
	qphOwnerType_None,		///< Nothing: a static collider.
	qphOwnerType_Rigidbody,	///< A rigidbody.
	qphOwnerType_Softbody,	///< A softbody.
} qphOwnerType;

/** @brief Which part of a shape a hit or contact is on. Same values as Quanta::ShapeFeature. */
typedef enum qphShapeFeature
{
	qphShapeFeature_Convex,			///< A convex shape, which has no elements.
	qphShapeFeature_Triangle,		///< A triangle of a mesh or height field.
	qphShapeFeature_SoftParticle,	///< A particle of a softbody.
	qphShapeFeature_SoftSegment,	///< A segment between two particles of a softbody.
	qphShapeFeature_SoftTriangle,	///< A triangle between three particles of a softbody.
} qphShapeFeature;

// ---- Collider ----

/** @brief Gets the collider's shape. */
QPH_API qphShapeHandle qphCollider_GetShape(const qphWorld* world, qphColliderHandle collider);
/** @brief Swaps the collider's shape. */
QPH_API void qphCollider_SetShape(qphWorld* world, qphColliderHandle collider, qphShapeHandle shape);
/** @brief Gets what the collider is attached to. */
QPH_API qphOwnerType qphCollider_GetOwnerType(const qphWorld* world, qphColliderHandle collider);
/** @brief Gets the rigidbody the collider is attached to, or an invalid handle. */
QPH_API qphRigidbodyHandle qphCollider_GetRigidbody(const qphWorld* world, qphColliderHandle collider);
/** @brief Gets the softbody the collider is attached to, or an invalid handle. */
QPH_API qphSoftbodyHandle qphCollider_GetSoftbody(const qphWorld* world, qphColliderHandle collider);
/** @brief Gets the collider's pose relative to its rigidbody, or in world space for a static collider. */
QPH_API qphPose qphCollider_GetLocalPose(const qphWorld* world, qphColliderHandle collider);
/** @brief Sets the collider's pose relative to its rigidbody, or in world space for a static collider. */
QPH_API void qphCollider_SetLocalPose(qphWorld* world, qphColliderHandle collider, qphPose pose);
/** @brief Gets the collider's pose in world space. */
QPH_API qphPose qphCollider_GetWorldPose(const qphWorld* world, qphColliderHandle collider);
/** @brief Gets the collider's bounds in world space. */
QPH_API qphBounds qphCollider_GetBounds(const qphWorld* world, qphColliderHandle collider);
/** @brief Gets the collider's collision layer. */
QPH_API int32_t qphCollider_GetLayer(const qphWorld* world, qphColliderHandle collider);
/** @brief Sets the collider's collision layer, from 0 to 31. */
QPH_API void qphCollider_SetLayer(qphWorld* world, qphColliderHandle collider, int32_t layer);
/** @brief Returns whether the collider is a trigger. */
QPH_API bool qphCollider_IsTrigger(const qphWorld* world, qphColliderHandle collider);
/** @brief Makes the collider a trigger, or solid. */
QPH_API void qphCollider_SetTrigger(qphWorld* world, qphColliderHandle collider, bool trigger);
/** @brief Returns whether the collider's contacts report begin and end events. */
QPH_API bool qphCollider_AreContactEventsEnabled(const qphWorld* world, qphColliderHandle collider);
/** @brief Turns the collider's contact events on or off. */
QPH_API void qphCollider_SetContactEventsEnabled(qphWorld* world, qphColliderHandle collider, bool enable);
/** @brief Gets the collider's surface material. */
QPH_API qphSurfaceMaterialHandle qphCollider_GetSurfaceMaterial(const qphWorld* world, qphColliderHandle collider);
/** @brief Sets the collider's surface material. */
QPH_API void qphCollider_SetSurfaceMaterial(qphWorld* world, qphColliderHandle collider, qphSurfaceMaterialHandle material);

QPH_EXTERN_C_END
