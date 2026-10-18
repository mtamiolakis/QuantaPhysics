#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include "SoftbodyCollisionShape.h"

namespace Quanta
{
	struct SoftColliderDescription
	{
		friend class ColliderCollection;

	private:
		SoftbodyHandle body;
		SoftbodyCollisionType type;

		float thickness = 0.05f; // Particle Radius, or maybe surface thickness
		bool selfCollision = false;

		SurfaceMaterialHandle surfaceMaterial = 0;
	public:
		SoftColliderDescription(const SoftbodyHandle body, const SoftbodyCollisionType collisionType, float thickness, bool selfCollision)
			: body(body), type(collisionType), thickness(thickness), selfCollision(selfCollision)
		{}

		SoftColliderDescription(const SoftbodyHandle body, const SoftbodyCollisionType collisionType, const SurfaceMaterialHandle surfaceMaterial, float thickness, bool selfCollision)
			: body(body), type(collisionType), thickness(thickness), selfCollision(selfCollision)
		{}
	};
}