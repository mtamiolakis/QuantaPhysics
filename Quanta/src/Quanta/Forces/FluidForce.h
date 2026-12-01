#pragma once

#include <Quanta/Handles/ColliderHandle.h>

namespace Quanta
{
	class PhysicsWorld;
	struct FluidFlow;

	// Adds the fluid's force on one collider to its owner's forces for the next step. Statics, triggers, meshes and height fields are skipped.
	void ApplyFluidForce(PhysicsWorld& world, ColliderHandle collider, const FluidFlow& flow, bool wake);
}