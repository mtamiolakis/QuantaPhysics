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

		float contactRadius = 0.05f; // The particle radius or the thickness of the triangles.
		bool selfCollision = false;

		std::vector<uint32_t> surfaceTriangles;
		std::vector<uint32_t> surfaceParticles;
	
		// Collision Acceleration
		bool hasHashGridBuilt;
		float averageSurfaceEdge = 0.0f; // Computed once, when collider is added.
		Collections::UniformSpatialHashGrid hashGrid;
		std::vector<Math::Vector3> hashGridPositionsPacked;
	};

	// Compute automatic contact radius, based on the mesh's average surface edge.
	inline float AutomaticContactRadius(SoftbodyCollisionType type, float averageSurfaceEdge)
	{
		// Triangles already close the surface: a thin skin is enough.
		// Particles alone are spheres, which must touch their neighbours, or bodies slip between them.
		return type == SoftbodyCollisionType::SurfaceTriangles
			? 0.05f * averageSurfaceEdge
			: 0.5f * averageSurfaceEdge;
	}
}