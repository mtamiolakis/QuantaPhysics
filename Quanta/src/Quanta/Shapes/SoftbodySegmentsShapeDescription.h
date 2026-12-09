#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Shapes/ShapeType.h>

#include <cstdint>
#include <vector>

namespace Quanta
{
	/**
	 * @brief Describes a shape made of capsules between pairs of a softbody's particles, for ropes and rods.
	 *
	 * Add it with PhysicsWorld::AddSoftbodySegmentsShape, then attach it to the same softbody with a collider.
	 * RopeBuilder writes the segments to SoftbodyBuildOutput::shapeIndices.
	 * @ingroup Shapes
	 */
	struct SoftbodySegmentsShapeDescription
	{
		static constexpr ShapeType Type = ShapeType::SoftbodySegments;

		SoftbodyHandle body;				///< The softbody the particles belong to.
		float contactRadius = 0.0f;			///< The capsules' radius. Must be positive.
		bool selfCollision = false;			///< Whether the segments collide with each other. Neighboring segments never do.
		std::vector<uint32_t> segments;		///< 2 particle indices per segment. Must not be empty. With self collision, make segments at least as long as the diameter.

		/**
		 * @brief Describes a tube along the given segments of the softbody.
		 * @param body The softbody.
		 * @param segments 2 particle indices per segment.
		 * @param contactRadius The capsules' radius. Must be positive.
		 * @param selfCollision Whether the segments collide with each other.
		 */
		SoftbodySegmentsShapeDescription(SoftbodyHandle body, const std::vector<uint32_t>& segments, float contactRadius, bool selfCollision = false)
			: body(body), contactRadius(contactRadius), selfCollision(selfCollision), segments(segments)
		{}
	};
}