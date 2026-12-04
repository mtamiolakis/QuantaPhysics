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

		uint8_t flags; // Packed: layer (5 bits), trigger, trigger events, contact events

		uint8_t GetLayer() const
		{
			return (uint8_t)(flags & 0b00011111);
		}

		void SetLayer(uint8_t layer)
		{
			// Layers 0-31 use the low 5 bits; keep the other flags (trigger, ...).
			flags = (uint8_t)((flags & ~0b00011111) | (layer & 0b00011111));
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

		bool GetEnableTriggerEvents() const
		{
			return (bool)(flags & 0b01000000);
		}

		void SetEnableTriggerEvents(bool enable)
		{
			if (enable)
				flags |= 0b01000000;
			else
				flags &= ~0b01000000;
		}

		bool GetEnableContactEvents() const
		{
			return (bool)(flags & 0b10000000);
		}

		void SetEnableContactEvents(bool enable)
		{
			if (enable)
				flags |= 0b10000000;
			else
				flags &= ~0b10000000;
		}
	};
}