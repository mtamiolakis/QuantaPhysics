#include <qtpch.h>

#include "PhysicsWorld.h"

Quanta::PhysicsWorld::PhysicsWorld()
	:PhysicsWorld::PhysicsWorld(PhysicsWorldMemoryAllocationOptions::Default(), PhysicsWorldOptions::Default())
{
	
}

Quanta::PhysicsWorld::PhysicsWorld(const PhysicsWorldMemoryAllocationOptions& allocOptions, const PhysicsWorldOptions& options)
	:allocationOptions(allocOptions), softbodies(allocOptions.initialSoftbodyAllocationSize), rigidbodies(allocOptions.initialRigidbodyAllocationSize), joints(), shapes(), colliders(), broadPhase(), narrowPhase(), solver(softbodies, rigidbodies, joints, narrowPhase), options(options)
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

	// Find broad phase pairs
	broadPhase.GeneratePairs();

	// Build contact lists
	narrowPhase.GenerateContacts(broadPhase, colliders, shapes, rigidbodies, options.contactOffset, dt);

	// Solve
	solver.Step(options, dt);

	// Update colliders
	colliders.UpdateRigidbodyColliders(rigidbodies, shapes, broadPhase, options.contactOffset, dt);
	colliders.UpdateSoftbodyColliders();

	// TODO: Sleep bodies
}
