#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include "SoftbodyCollisionShape.h"
#include <assert.h>

namespace Quanta
{
	struct SoftColliderDescription
	{
		friend class ColliderCollection;
	public:
		static constexpr float kAutomaticContactRadius = -1.0f;

	private:
		SoftbodyHandle body;
		SoftbodyCollisionType type;

		float contactRadius = kAutomaticContactRadius; // Particle Radius, or surface thickness (-1.0f for automatic value based on mesh)
		bool selfCollision = false;

		// Collision Options
		uint8_t layer;
		bool isTrigger;

		SurfaceMaterialHandle surfaceMaterial = 0;
	public:
		SoftColliderDescription(const SoftbodyHandle body, const SoftbodyCollisionType collisionType, const SurfaceMaterialHandle surfaceMaterial, float contactRadius, bool selfCollision, int layer, bool isTrigger)
			: body(body), type(collisionType), contactRadius(contactRadius), selfCollision(selfCollision), surfaceMaterial(surfaceMaterial), layer(0u), isTrigger(isTrigger)
		{
			SetLayer(layer);
		}
		
		SoftColliderDescription(const SoftbodyHandle body, const SoftbodyCollisionType collisionType, const SurfaceMaterialHandle surfaceMaterial, bool selfCollision)
			: SoftColliderDescription(body, collisionType, surfaceMaterial, kAutomaticContactRadius, selfCollision, 0u, false)
		{}

		SoftColliderDescription(const SoftbodyHandle body, const SoftbodyCollisionType collisionType, bool selfCollision)
			: SoftColliderDescription(body, collisionType, 0, selfCollision)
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

		void SetAutomaticContactRadius()
		{
			contactRadius = kAutomaticContactRadius;
		}

		void SetContactRadius(float value)
		{
			contactRadius = value;
		}
	};
}