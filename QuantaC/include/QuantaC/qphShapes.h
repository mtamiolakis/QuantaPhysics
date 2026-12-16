#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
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

/** @brief Returns whether the shape exists. */
QPH_API bool qphWorld_ShapeExists(const qphWorld* world, qphShapeHandle shape);

/** @brief Removes the shape. A shape still used by a collider isn't removed and reports an error. */
QPH_API void qphWorld_RemoveShape(qphWorld* world, qphShapeHandle shape);

QPH_EXTERN_C_END
