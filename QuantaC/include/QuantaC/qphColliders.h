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

QPH_EXTERN_C_END
