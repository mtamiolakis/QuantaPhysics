#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Collisions/BroadPhase/BroadPhaseProxyIndex.h>

namespace Quanta
{
	struct Collider
	{
		OwnerHandle owner;

		ShapeHandle shape;

		Math::Pose localPose;

		BroadPhaseProxyIndex broadPhaseProxy;
		
		uint8_t layer; // Collision layer
		uint8_t flags; // Flags for is trigger, etc
	};

	struct PhysicsMaterial
	{
		float staticFriction;
		float kineticFriction;

		// TODO: Add everything else needed.
	};
}