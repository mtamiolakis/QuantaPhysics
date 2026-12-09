#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/ShapeFeature.h>

namespace Quanta
{
	/**
	 * @brief One side of a contact point: the part of the collider that touched.
	 * @ingroup Events
	 */
	struct ContactFeature
	{
		ShapeFeature feature = ShapeFeature::Convex;		///< The kind of part that touched.
		int index = -1;										///< The shape's own triangle, particle or segment index. -1 for a convex shape.
		Math::Vector3 barycentric = Math::Vector3::Zero();	///< Where on the element: (1, 0, 0) for a particle, (1 - t, t, 0) for a segment.
	};

	/**
	 * @brief One point of a contact, in world space.
	 * @ingroup Events
	 */
	struct ContactPointInfo
	{
		/**
		 * @brief The point midway between the two surfaces.
		 *
		 * The point is found at detection and carried with the bodies to the end of the step,
		 * so it may trail a fast body a little bit.
		 */
		Math::Vector3 position;
		Math::Vector3 normal;		///< The contact normal, from collider A towards collider B.
		float separation;			///< The distance between the surfaces along the normal. Negative when they overlap.
		float normalImpulse;		///< The impulse that pushed the surfaces apart during the last step. Above 0 if the point touched at any time in it. Divide by the step time for a force.
		ContactFeature featureA;	///< The part of collider A that touched.
		ContactFeature featureB;	///< The part of collider B that touched.
	};
}