#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include "SoftbodyCollisionShape.h"
#include <assert.h>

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

		// Collision Options
		uint8_t layer;
		bool isTrigger;

		SurfaceMaterialHandle surfaceMaterial = 0;
	public:
		SoftColliderDescription(const SoftbodyHandle body, const SoftbodyCollisionType collisionType, const SurfaceMaterialHandle surfaceMaterial, float thickness, bool selfCollision, int layer, bool isTrigger)
			: body(body), type(collisionType), thickness(thickness), selfCollision(selfCollision), surfaceMaterial(surfaceMaterial), layer(0u), isTrigger(isTrigger)
		{
			SetLayer(layer);
		}
		
		SoftColliderDescription(const SoftbodyHandle body, const SoftbodyCollisionType collisionType, const SurfaceMaterialHandle surfaceMaterial, float thickness, bool selfCollision)
			: SoftColliderDescription(body, collisionType, surfaceMaterial, thickness, selfCollision, 0u, false)
		{}

		SoftColliderDescription(const SoftbodyHandle body, const SoftbodyCollisionType collisionType, float thickness, bool selfCollision)
			: SoftColliderDescription(body, collisionType, 0, thickness, selfCollision)
		{}

		void SetLayer(int layer)
		{
			assert(layer >= 0 && layer < 32);

			this->layer = (uint8_t)layer;
		}

		int GetLayer() const
		{
			return (int)this->layer;
		}

		void SetIsTrigger(bool isTrigger)
		{
			this->isTrigger = isTrigger;
		}

		bool GetIsTrigger() const
		{
			return this->isTrigger;
		}
	};
}