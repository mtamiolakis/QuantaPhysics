#pragma once

namespace Quanta
{
	class PhysicsWorld;

	// Adds every force field's push to the awake bodies inside it, for this step.
	void ApplyForceFields(PhysicsWorld& world);
}