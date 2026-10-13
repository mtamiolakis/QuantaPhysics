#include <qtpch.h>

#include "PhysicsWorld.h"

Quanta::PhysicsWorld::PhysicsWorld()
	:PhysicsWorld::PhysicsWorld(PhysicsWorldMemoryAllocationOptions::Default(), PhysicsWorldOptions::Default())
{
	
}

Quanta::PhysicsWorld::PhysicsWorld(const PhysicsWorldMemoryAllocationOptions& allocOptions, const PhysicsWorldOptions& options)
	:allocationOptions(allocOptions), softbodies(allocOptions.initialSoftbodyAllocationSize), rigidbodies(allocOptions.initialRigidbodyAllocationSize), joints(), shapes(), colliders(), broadPhase(), solver(softbodies, rigidbodies, joints), options(options)
{
}

// Step the simulation forward.
inline void Quanta::PhysicsWorld::TimeStep(float dt)
{
	if (dt <= 0)
	{
		return;
	}

	// Before solving do bookeeping:
	// - Apply body updates
	softbodies.ApplyPendingChanges();

	// TODO: Detect Collisions
	// Build contact lists

	// Solve
	solver.Step(options, dt);

	// Update colliders
	colliders.UpdateRigidbodyColliders(rigidbodies, shapes, broadPhase);
	colliders.UpdateSoftbodyColliders();

	// TODO: Sleep bodies
}
