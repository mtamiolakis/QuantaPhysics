#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>
#include <QuantaC/qphColliders.h>

QPH_EXTERN_C_BEGIN

/** @brief A raycast hit. */
typedef struct qphRaycastResult
{
	const void* world;			///< Internal: the world the query ran in.
	qphColliderHandle collider;	///< The collider that was hit.
	uint32_t owner;				///< Internal: what the collider is attached to.
	qphShapeHandle shape;		///< The hit collider's shape.
	uint8_t feature;			///< Internal: which kind of part was hit.
	int32_t index;				///< Internal: the triangle, particle or segment that was hit.
	qphVec3 barycentric;		///< Internal: the hit element's corner weights.
	float distance;				///< How far along the ray the hit is.
	qphVec3 worldPosition;		///< The hit point on the collider's surface, in world space.
	qphVec3 worldNormal;		///< The surface normal at the hit, pointing out of the collider, in world space.
} qphRaycastResult;

/**
 * @brief Finds the nearest collider hit by the ray.
 * @param layerMask The layers to test against.
 * @param hitTriggers Whether trigger colliders are hit.
 * @param outHit The nearest hit. Only written if there is one.
 * @return true if the ray hit a collider.
 */
QPH_API bool qphWorld_Raycast(qphWorld* world, qphRay ray, qphLayerMask layerMask, bool hitTriggers, qphRaycastResult* outHit);

QPH_EXTERN_C_END
