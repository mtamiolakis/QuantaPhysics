#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Shapes/ShapeType.h>

#include <cstdint>
#include <vector>

namespace Quanta
{
	// A shape with softbody segments (capsules between two particles)
	struct SoftbodySegmentsShapeDescription
	{
		static constexpr ShapeType Type = ShapeType::SoftbodySegments;

		SoftbodyHandle body;
		float contactRadius = -1.0f;        // The capsules' radius. -1.0f for automatic
		bool selfCollision = false;
		std::vector<uint32_t> segments;     // 2 particle indices each, at least the diameter long (self collision only skips neighbouring segments). If left empty consecutive particles (0-1, 1-2, ...) will be used.

		/// <summary>
		/// A tube through the softbody's particles, in order.
		/// </summary>
		/// <param name="body">The softbody to get particles from.</param>
		/// <param name="contactRadius">The capsules' radius. Use -1.0f for automatic radius.</param>
		/// <param name="selfCollision">Whether the body should collide with itself.</param>
		SoftbodySegmentsShapeDescription(SoftbodyHandle body, float contactRadius = -1.0f, bool selfCollision = false)
			: body(body), contactRadius(contactRadius), selfCollision(selfCollision)
		{}

		/// <summary>
		/// A tube along the given segments of the softbody.
		/// </summary>
		/// <param name="body">The softbody to get particles from.</param>
		/// <param name="segments">2 particle indices per segment.</param>
		/// <param name="contactRadius">The capsules' radius. Use -1.0f for automatic radius.</param>
		/// <param name="selfCollision">Whether the body should collide with itself.</param>
		SoftbodySegmentsShapeDescription(SoftbodyHandle body, const std::vector<uint32_t>& segments, float contactRadius = -1.0f, bool selfCollision = false)
			: body(body), contactRadius(contactRadius), selfCollision(selfCollision), segments(segments)
		{}
	};
}