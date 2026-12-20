#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphSpans.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>

QPH_EXTERN_C_BEGIN

/** @brief A box shape, centered on its pose. Same layout as Quanta::BoxDescription. */
typedef struct qphBoxDescription
{
	qphVec3 extents;	///< The full size along the local X, Y and Z axes. Must be positive.
} qphBoxDescription;

/** @brief A sphere shape, centered on its pose. Same layout as Quanta::SphereDescription. */
typedef struct qphSphereDescription
{
	float radius;	///< The radius. Must be positive.
} qphSphereDescription;

/** @brief A capsule shape along its local Y axis, centered on its pose. Same layout as Quanta::CapsuleDescription. */
typedef struct qphCapsuleDescription
{
	float radius;	///< The radius of the cylinder and the end caps. Must be positive.
	float height;	///< The length of the cylinder between the end caps' centers. Can be 0, which makes a sphere.
} qphCapsuleDescription;

/** @brief Adds a box shape. Attach it to the world with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddBoxShape(qphWorld* world, const qphBoxDescription* desc);

/** @brief Adds a sphere shape. Attach it to the world with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddSphereShape(qphWorld* world, const qphSphereDescription* desc);

/** @brief Adds a capsule shape. Attach it to the world with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddCapsuleShape(qphWorld* world, const qphCapsuleDescription* desc);

/**
 * @brief Spheres on a softbody's particles. Attach it to the softbody with a collider.
 * The particles array is copied when the shape is added.
 */
typedef struct qphSoftbodyParticlesShapeDescription
{
	qphSoftbodyHandle body;		///< The softbody the particles belong to.
	float particleRadius;		///< The spheres' radius. Must be positive.
	bool selfCollision;			///< Whether the particles collide with each other.
	qphUInt32Span particles;	///< The particles' indices. Empty uses all of them.
} qphSoftbodyParticlesShapeDescription;

/**
 * @brief Capsules between pairs of a softbody's particles, for ropes. Attach it to the softbody with a collider.
 * The segments array is copied when the shape is added.
 */
typedef struct qphSoftbodySegmentsShapeDescription
{
	qphSoftbodyHandle body;		///< The softbody the particles belong to.
	float contactRadius;		///< The capsules' radius. Must be positive.
	bool selfCollision;			///< Whether the segments collide with each other. Neighboring segments never do.
	qphUInt32Span segments;		///< 2 particle indices per segment. Must not be empty.
} qphSoftbodySegmentsShapeDescription;

/**
 * @brief Thick triangles between a softbody's particles, for cloth and surfaces. Attach it to the softbody with a collider.
 * The triangles array is copied when the shape is added.
 */
typedef struct qphSoftbodyTrianglesShapeDescription
{
	qphSoftbodyHandle body;		///< The softbody the particles belong to.
	float contactRadius;		///< The surface's thickness. Must be positive.
	bool selfCollision;			///< Whether the triangles collide with each other.
	bool doubleSided;			///< Whether the triangles collide from both sides, or only from the side they face.
	qphUInt32Span triangles;	///< 3 particle indices per triangle, wound so (b - a) x (c - a) points out. Must not be empty.
} qphSoftbodyTrianglesShapeDescription;

/** @brief Adds a softbody particles shape. Attach it to its softbody with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddSoftbodyParticlesShape(qphWorld* world, const qphSoftbodyParticlesShapeDescription* desc);

/** @brief Adds a softbody segments shape. Attach it to its softbody with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddSoftbodySegmentsShape(qphWorld* world, const qphSoftbodySegmentsShapeDescription* desc);

/** @brief Adds a softbody triangles shape. Attach it to its softbody with qphWorld_AddCollider. */
QPH_API qphShapeHandle qphWorld_AddSoftbodyTrianglesShape(qphWorld* world, const qphSoftbodyTrianglesShapeDescription* desc);

/** @brief Returns whether the shape exists. */
QPH_API bool qphWorld_ShapeExists(const qphWorld* world, qphShapeHandle shape);

/** @brief Removes the shape. A shape still used by a collider isn't removed and reports an error. */
QPH_API void qphWorld_RemoveShape(qphWorld* world, qphShapeHandle shape);

QPH_EXTERN_C_END
