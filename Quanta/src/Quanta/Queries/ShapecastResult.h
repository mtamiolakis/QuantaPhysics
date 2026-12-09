#pragma once

#include <Quanta/Queries/QueryResult.h>

namespace Quanta
{
	/**
	 * @brief A shape cast hit. See PhysicsWorld::Spherecast, PhysicsWorld::Capsulecast and PhysicsWorld::Boxcast.
	 *
	 * `worldPosition` is on the hit collider's surface, and `worldNormal` points out of it towards the cast shape.
	 * @ingroup Queries
	 */
	struct ShapecastResult : QueryResult
	{
		bool startedOverlapping = false;	///< Whether the shape already overlapped the collider at the start. `distance` is then 0.
		float depth = 0.0f;					///< How deep the shape started inside the collider, if it started overlapping.
	};
}