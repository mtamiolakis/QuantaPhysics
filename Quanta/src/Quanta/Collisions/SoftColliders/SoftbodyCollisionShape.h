#pragma once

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
	};
}