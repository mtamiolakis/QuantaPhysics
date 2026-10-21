#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>
#include <Quanta/Collisions/BroadPhase/BroadPhaseProxyIndex.h>

namespace Quanta
{
	struct Collider
	{
		OwnerHandle owner;
		ShapeHandle shape;

		Math::Pose localPose;

		BroadPhaseProxyIndex broadPhaseProxy;
		
		SurfaceMaterialHandle surfaceMaterial;

		uint8_t flags; // Packed Value: Layer & IsTrigger (2-bits free, use them if needed)

		uint8_t GetLayer() const
		{
			return (uint8_t)(flags & 0b00011111);
		}

		void SetLayer(uint8_t layer)
		{
			// Assuming that the given layer is not grater than 31
			flags |= (uint8_t)(layer);
		}

		bool GetIsTrigger() const
		{
			return (bool)(flags & 0b00100000);
		}

		void SetIsTrigger(bool isTrigger)
		{
			if (isTrigger)
				flags |= 0b00100000;
			else
				flags &= ~0b00100000;
		}
	};
}