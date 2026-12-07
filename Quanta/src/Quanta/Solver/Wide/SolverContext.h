#pragma once

#include <Quanta/Solver/ConstraintSolvers.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>

namespace Quanta
{
	// Everyting a constraint solve needs from the current substep.
	struct SolverContext
	{
		float invHSqr = 0.0f;
		float h = 0.0f;
		RigidbodyCollection* rigidbodies = nullptr;
		SoftbodyCollection* softbodies = nullptr;
		bool reversePoints = false;   // Flips to mark that we solve the contacts in reverse order for this substep. (This stabilizes big stacks)
		float restingSpeed = 0.0f;    // Below this approach speed a contact doesn't bounce
		bool firstSubstep = false;	  // Each contact's push total starts over on the first substep of a step
		float maxPush = FLT_MAX;	  // The deepest overlap a contact corrects in this substep: maxDepenetrationVelocity * h

		// The body's state. nullptr for the world or a body outside the active set.
		RigidbodyState* State(const RigidbodyHandle body) const
		{
			if (!body.IsValid())
				return nullptr;

			const RigidbodyMemoryLocation& location = rigidbodies->handleToMemoryLocation[body];
			return location.GetSetIndex() == 0 ? &rigidbodies->GetActiveSet().currState[location.GetIndex()] : nullptr;
		}

		// The body for the velocity pass. Empty for the world or a body outside the active set.
		ConstraintSolvers::VelocityBody Velocity(const RigidbodyHandle body) const
		{
			if (!body.IsValid())
				return {};

			const RigidbodyMemoryLocation& location = rigidbodies->handleToMemoryLocation[body];
			if (location.GetSetIndex() != 0)
				return {};

			RigidbodySet& active = rigidbodies->GetActiveSet();
			const uint32_t index = location.GetIndex();
			return { &active.currState[index], &active.vel[index], &active.invInertiaWorld[index] };
		}

		// The body's state in whichever set it's in. nullptr for the world.
		RigidbodyState* StateInAnySet(const RigidbodyHandle body) const
		{
			if (!body.IsValid())
				return nullptr;

			const RigidbodyMemoryLocation& location = rigidbodies->handleToMemoryLocation[body];
			return &rigidbodies->bodySets[location.GetSetIndex()].currState[location.GetIndex()];
		}

		// The body for the velocity pass, in whichever set it's in. Empty for the world.
		ConstraintSolvers::VelocityBody VelocityInAnySet(const RigidbodyHandle body) const
		{
			if (!body.IsValid())
				return {};

			const RigidbodyMemoryLocation& location = rigidbodies->handleToMemoryLocation[body];
			RigidbodySet& set = rigidbodies->bodySets[location.GetSetIndex()];
			const uint32_t index = location.GetIndex();
			return { &set.currState[index], &set.vel[index], &set.invInertiaWorld[index] };
		}

		Softbody& Body(const SoftbodyHandle body) const { return softbodies->GetInternalSoftbody(body); }
	};
}