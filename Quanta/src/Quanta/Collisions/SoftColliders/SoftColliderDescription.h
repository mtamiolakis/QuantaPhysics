#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>

namespace Quanta
{
	enum class SoftColliderType
	{
		Particles,
		Surface
	};

	struct SoftColliderDescription
	{
	private:
		SoftbodyHandle body;
		SoftColliderType type;

		float thickness = 0.05f; // Particle Radius, or maybe surface thickness
		bool selfCollision = false;

	public:
		SoftColliderDescription(const SoftbodyHandle body, const SoftColliderType collisionType, float thickness, bool selfCollision)
			: body(body), type(collisionType), thickness(thickness), selfCollision(selfCollision)
		{}
	};
}