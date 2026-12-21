#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>
#include <QuantaC/qphShapes.h>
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

/** @brief A shape cast hit. */
typedef struct qphShapecastResult
{
	const void* world;			///< Internal: the world the query ran in.
	qphColliderHandle collider;	///< The collider that was hit.
	uint32_t owner;				///< Internal: what the collider is attached to.
	qphShapeHandle shape;		///< The hit collider's shape.
	uint8_t feature;			///< Internal: which kind of part was hit.
	int32_t index;				///< Internal: the triangle, particle or segment that was hit.
	qphVec3 barycentric;		///< Internal: the hit element's corner weights.
	float distance;				///< How far along the path the hit is.
	qphVec3 worldPosition;		///< The hit point on the collider's surface, in world space.
	qphVec3 worldNormal;		///< The surface normal at the hit, pointing out of the collider, in world space.
	bool startedOverlapping;	///< Whether the shape already overlapped the collider at the start. distance is then 0.
	float depth;				///< How deep the shape started inside the collider, if it started overlapping.
} qphShapecastResult;

// Every query takes the layers to test against and whether trigger colliders are hit.
// The nearest-hit queries write outHit only if there is a hit. The Any queries stop at the first hit found, not the nearest.
// The All queries keep the nearest `capacity` hits, in no particular order, and return how many they wrote.
// Overlaps stop once the buffer is full and return how many colliders they wrote.

/**
 * @brief Finds the nearest collider hit by the ray.
 * @param layerMask The layers to test against.
 * @param hitTriggers Whether trigger colliders are hit.
 * @param outHit The nearest hit. Only written if there is one.
 * @return true if the ray hit a collider.
 */
QPH_API bool qphWorld_Raycast(qphWorld* world, qphRay ray, qphLayerMask layerMask, bool hitTriggers, qphRaycastResult* outHit);

/** @brief Finds any collider hit by the ray, stopping at the first one found. */
QPH_API bool qphWorld_RaycastAny(qphWorld* world, qphRay ray, qphLayerMask layerMask, bool hitTriggers, qphRaycastResult* outHit);
/** @brief Finds the colliders hit by the ray. */
QPH_API int32_t qphWorld_RaycastAll(qphWorld* world, qphRay ray, qphLayerMask layerMask, bool hitTriggers, qphRaycastResult* outHits, int32_t capacity);

/** @brief Sweeps a sphere along the path and finds the nearest collider it hits. */
QPH_API bool qphWorld_Spherecast(qphWorld* world, const qphSphereDescription* sphere, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit);
/** @brief Sweeps a sphere along the path and finds any collider it hits. */
QPH_API bool qphWorld_SpherecastAny(qphWorld* world, const qphSphereDescription* sphere, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit);
/** @brief Sweeps a sphere along the path and finds the colliders it hits. */
QPH_API int32_t qphWorld_SpherecastAll(qphWorld* world, const qphSphereDescription* sphere, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHits, int32_t capacity);
/** @brief Finds the colliders overlapping a sphere at a pose in world space. */
QPH_API int32_t qphWorld_OverlapSphere(qphWorld* world, const qphSphereDescription* sphere, qphPose worldPose, qphLayerMask layerMask, bool hitTriggers, qphColliderHandle* outColliders, int32_t capacity);

/** @brief Sweeps a capsule along the path and finds the nearest collider it hits. */
QPH_API bool qphWorld_Capsulecast(qphWorld* world, const qphCapsuleDescription* capsule, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit);
/** @brief Sweeps a capsule along the path and finds any collider it hits. */
QPH_API bool qphWorld_CapsulecastAny(qphWorld* world, const qphCapsuleDescription* capsule, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit);
/** @brief Sweeps a capsule along the path and finds the colliders it hits. */
QPH_API int32_t qphWorld_CapsulecastAll(qphWorld* world, const qphCapsuleDescription* capsule, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHits, int32_t capacity);
/** @brief Finds the colliders overlapping a capsule at a pose in world space. */
QPH_API int32_t qphWorld_OverlapCapsule(qphWorld* world, const qphCapsuleDescription* capsule, qphPose worldPose, qphLayerMask layerMask, bool hitTriggers, qphColliderHandle* outColliders, int32_t capacity);

/** @brief Sweeps a box along the path and finds the nearest collider it hits. */
QPH_API bool qphWorld_Boxcast(qphWorld* world, const qphBoxDescription* box, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit);
/** @brief Sweeps a box along the path and finds any collider it hits. */
QPH_API bool qphWorld_BoxcastAny(qphWorld* world, const qphBoxDescription* box, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHit);
/** @brief Sweeps a box along the path and finds the colliders it hits. */
QPH_API int32_t qphWorld_BoxcastAll(qphWorld* world, const qphBoxDescription* box, qphQuat rotation, qphRay path, qphLayerMask layerMask, bool hitTriggers, qphShapecastResult* outHits, int32_t capacity);
/** @brief Finds the colliders overlapping a box at a pose in world space. */
QPH_API int32_t qphWorld_OverlapBox(qphWorld* world, const qphBoxDescription* box, qphPose worldPose, qphLayerMask layerMask, bool hitTriggers, qphColliderHandle* outColliders, int32_t capacity);

// ---- Hit details ----

/** @brief Gets which kind of part was hit: the whole convex shape, a triangle, or a softbody particle, segment or triangle. */
QPH_API qphShapeFeature qphRaycastResult_GetFeature(const qphRaycastResult* hit);
/** @brief Gets what the hit collider is attached to. */
QPH_API qphOwnerType qphRaycastResult_GetColliderOwnerType(const qphRaycastResult* hit);
/** @brief Gets the rigidbody the hit collider is attached to, or an invalid handle. */
QPH_API qphRigidbodyHandle qphRaycastResult_GetRigidbody(const qphRaycastResult* hit);
/** @brief Gets the softbody the hit collider is attached to, or an invalid handle. */
QPH_API qphSoftbodyHandle qphRaycastResult_GetSoftbody(const qphRaycastResult* hit);
/** @brief Gets the index of the triangle that was hit, in its shape. The feature must be a triangle or soft triangle. */
QPH_API int32_t qphRaycastResult_GetTriangleIndex(const qphRaycastResult* hit);
/** @brief Gets the index of the particle that was hit, in its shape. The feature must be a soft particle. */
QPH_API int32_t qphRaycastResult_GetShapeParticleIndex(const qphRaycastResult* hit);
/** @brief Gets the index of the segment that was hit, in its shape. The feature must be a soft segment. */
QPH_API int32_t qphRaycastResult_GetSegmentIndex(const qphRaycastResult* hit);
/** @brief Gets the weights of the hit element's corners at the hit point. */
QPH_API qphVec3 qphRaycastResult_GetBarycentric(const qphRaycastResult* hit);
/** @brief Gets the current velocity of the hit point, moving with the hit body, in world space. Zero for static colliders. */
QPH_API qphVec3 qphRaycastResult_GetPointVelocity(const qphRaycastResult* hit);
/** @brief Gets the hit collider's surface material. */
QPH_API qphSurfaceMaterialHandle qphRaycastResult_GetSurfaceMaterial(const qphRaycastResult* hit);
/** @brief Gets the current corners of the triangle that was hit, in world space. Returns false if the hit isn't on a triangle. */
QPH_API bool qphRaycastResult_GetTriangle(const qphRaycastResult* hit, qphVec3* outA, qphVec3* outB, qphVec3* outC);

/** @brief Gets which kind of part was hit: the whole convex shape, a triangle, or a softbody particle, segment or triangle. */
QPH_API qphShapeFeature qphShapecastResult_GetFeature(const qphShapecastResult* hit);
/** @brief Gets what the hit collider is attached to. */
QPH_API qphOwnerType qphShapecastResult_GetColliderOwnerType(const qphShapecastResult* hit);
/** @brief Gets the rigidbody the hit collider is attached to, or an invalid handle. */
QPH_API qphRigidbodyHandle qphShapecastResult_GetRigidbody(const qphShapecastResult* hit);
/** @brief Gets the softbody the hit collider is attached to, or an invalid handle. */
QPH_API qphSoftbodyHandle qphShapecastResult_GetSoftbody(const qphShapecastResult* hit);
/** @brief Gets the index of the triangle that was hit, in its shape. The feature must be a triangle or soft triangle. */
QPH_API int32_t qphShapecastResult_GetTriangleIndex(const qphShapecastResult* hit);
/** @brief Gets the index of the particle that was hit, in its shape. The feature must be a soft particle. */
QPH_API int32_t qphShapecastResult_GetShapeParticleIndex(const qphShapecastResult* hit);
/** @brief Gets the index of the segment that was hit, in its shape. The feature must be a soft segment. */
QPH_API int32_t qphShapecastResult_GetSegmentIndex(const qphShapecastResult* hit);
/** @brief Gets the weights of the hit element's corners at the hit point. */
QPH_API qphVec3 qphShapecastResult_GetBarycentric(const qphShapecastResult* hit);
/** @brief Gets the current velocity of the hit point, moving with the hit body, in world space. Zero for static colliders. */
QPH_API qphVec3 qphShapecastResult_GetPointVelocity(const qphShapecastResult* hit);
/** @brief Gets the hit collider's surface material. */
QPH_API qphSurfaceMaterialHandle qphShapecastResult_GetSurfaceMaterial(const qphShapecastResult* hit);
/** @brief Gets the current corners of the triangle that was hit, in world space. Returns false if the hit isn't on a triangle. */
QPH_API bool qphShapecastResult_GetTriangle(const qphShapecastResult* hit, qphVec3* outA, qphVec3* outB, qphVec3* outC);

QPH_EXTERN_C_END
