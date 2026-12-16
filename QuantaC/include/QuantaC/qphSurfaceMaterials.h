#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>

QPH_EXTERN_C_BEGIN

/** @brief How the values of two touching materials combine. When the two ask for different modes, the later one in this list is used. */
typedef enum qphCombineMode
{
	qphCombineMode_Average,			///< `(a + b) / 2`
	qphCombineMode_GeometricMean,	///< `sqrt(a * b)`
	qphCombineMode_Minimum,			///< `min(a, b)`
	qphCombineMode_Multiply,		///< `a * b`
	qphCombineMode_Maximum			///< `max(a, b)`
} qphCombineMode;

/** @brief How a collider's surface behaves in contacts. Same layout as Quanta::SurfaceMaterialDescription. Start from qphDefaultSurfaceMaterialDescription(). */
typedef struct qphSurfaceMaterialDescription
{
	float staticFriction;		///< The friction that holds resting contacts in place.
	float kineticFriction;		///< The friction while sliding.
	float restitution;			///< How much of the speed is kept after a bounce, from 0 to 1.
	float rollingResistance;	///< How much rolling shapes are slowed down.

	uint8_t frictionCombine;	///< A qphCombineMode.
	uint8_t restitutionCombine;	///< A qphCombineMode.
	uint8_t rollingCombine;		///< A qphCombineMode.
} qphSurfaceMaterialDescription;

/** @brief Gets the default material: static friction 0.6, kinetic friction 0.5, no bounce, rolling resistance 0.01, averaged. */
QPH_API qphSurfaceMaterialDescription qphDefaultSurfaceMaterialDescription(void);

/** @brief Adds a surface material. Assign it to colliders through their description. */
QPH_API qphSurfaceMaterialHandle qphWorld_AddSurfaceMaterial(qphWorld* world, const qphSurfaceMaterialDescription* desc);

/** @brief Returns whether the surface material exists. */
QPH_API bool qphWorld_SurfaceMaterialExists(const qphWorld* world, qphSurfaceMaterialHandle material);

/** @brief Changes the surface material's values. */
QPH_API void qphWorld_UpdateSurfaceMaterial(qphWorld* world, qphSurfaceMaterialHandle material, const qphSurfaceMaterialDescription* desc);

/** @brief Gets the surface material's values. */
QPH_API qphSurfaceMaterialDescription qphWorld_GetSurfaceMaterialDescription(qphWorld* world, qphSurfaceMaterialHandle material);

/** @brief Removes the surface material. It can't be the default material or be used by a collider. */
QPH_API void qphWorld_RemoveSurfaceMaterial(qphWorld* world, qphSurfaceMaterialHandle material);

QPH_EXTERN_C_END
