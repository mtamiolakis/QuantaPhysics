#pragma once

#include <Quanta/Collections/UniformSpatialHashGrid.h>
#include <Quanta/Handles/ColliderHandle.h>

namespace Quanta
{
	enum class SoftbodyCollisionType
	{
		Particles,
		SurfaceParticles,
		SurfaceTriangles
	};

	struct SoftbodyCollisionShape
	{
		ColliderHandle collider;
		SoftbodyCollisionType collisionType;

		float thickness = 0.05f;
		bool selfCollision = false;

		std::vector<uint32_t> surfaceTriangles;
		std::vector<uint32_t> surfaceParticles;
	
		// Collision Acceleration
		bool hasHashGridBuilt;
		float averageSurfaceEdge = 0.0f; // Computed once, when collider is added.
		Collections::UniformSpatialHashGrid surfaceHashGrid;
		std::vector<Math::Vector3> hashGridPositionsPacked;
	};
}