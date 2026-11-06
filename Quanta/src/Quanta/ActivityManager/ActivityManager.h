#pragma once

#include <Quanta/Collections/IdPool.h>

#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/Softbody.h>

#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Collisions/NarrowPhase/NarrowPhase.h>

namespace Quanta
{
	// Manages the body activity,
	// sleeps and awakes bodies.
	class ActivityManager
	{
	private:
		Collections::IdPool setIdPool; // Used to identify empty sets, to place the islands.

		void UpdateRigidbodySleepCandidates(RigidbodyCollection& rigidbodies, Collections::ThreadPool& threadPool)
		{
			RigidbodySet& activeSet = rigidbodies.GetActiveSet();
			if (activeSet.Size() == 0)
				return;

			Utilities::ParallelFor(threadPool, activeSet.Size(), 512, [&](int start, int end, int worker)
				{
					for (int i=start; i<end; i++)
					{
						const RigidbodyVelocity& bodyVelocity = activeSet.vel[i];
						BodyActivity& bodyActivity = activeSet.activity[i];

						const float currVel = bodyVelocity.linearVel.LengthSqr() + bodyVelocity.angularVel.LengthSqr();
						
						// Moving
						if (currVel > bodyActivity.sleepVelocityThreshold)
						{
							bodyActivity.sleepCandidate = false;
							bodyActivity.timestepsUnderThreshold = 0;
						}

						// Almost still, may need to sleep
						else
						{
							bodyActivity.timestepsUnderThreshold += 1;

							if (bodyActivity.timestepsUnderThreshold > bodyActivity.sleepTimestepsThreshold)
							{
								bodyActivity.sleepCandidate = true;
							}
						}
					}

				});
		}

		void UpdateSoftbodySleepCandidates(SoftbodyCollection& softbodies, Collections::ThreadPool& threadPool)
		{
			SoftbodySet& activeSet = softbodies.GetActiveSet();
			if (activeSet.Size() == 0)
				return;

			Utilities::ParallelFor(threadPool, activeSet.Size(), 2, [&](int start, int end, int worker)
				{
					for (int i = start; i < end; i++)
					{
						const Softbody& body = activeSet.bodies[i];
						BodyActivity& bodyActivity = activeSet.activity[i];

						bool underThreshold = true;

						for (int j = 0; j < body.ParticleCount(); j++)
						{
							if (body.vel[i].LengthSqr() > bodyActivity.sleepVelocityThreshold)
							{
								underThreshold = false;
								break;
							}
						}

						// Moving
						if (!underThreshold)
						{
							bodyActivity.sleepCandidate = false;
							bodyActivity.timestepsUnderThreshold = 0;
						}

						// Almost still, may need to sleep
						else
						{
							bodyActivity.timestepsUnderThreshold += 1;

							if (bodyActivity.timestepsUnderThreshold > bodyActivity.sleepTimestepsThreshold)
							{
								bodyActivity.sleepCandidate = true;
							}
						}
					}

				});
		}

	public:
		ActivityManager()
		{
			setIdPool.Get(); // Get set 0, since it is the active set.
		}

		void UpdateSleepCandidates(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, Collections::ThreadPool& threadPool)
		{
			UpdateRigidbodySleepCandidates(rigidbodies, threadPool);
			UpdateSoftbodySleepCandidates(softbodies, threadPool);
		}

		void SleepBodies(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase, NarrowPhase& narrowPhase)
		{
			// To do sleeping we need to:
			// 1) Create the connection graph and gather sleeping islands
			// 2) Move sleeping islands to inactive body/constraint sets
			// 3) TODO: Update the broad phase to move the sleeping bodies to the static tree

			if (rigidbodies.GetActiveSet().Size() == 0 && softbodies.GetActiveSet().Size() == 0)
				return;

		}
	
		/// Wakes the islands that an awake collider has contacts with, by the same test that links bodies into islands.
		/// Runs after the broad phase and before the solve, so no contact reaches a sleeping body.
		void WakeBodies(const PhysicsWorldOptions& options, const CollisionFilter& collisionFilter, NarrowPhase& narrowPhase,
			const SurfaceMaterialCollection& surfaceMaterials, const ShapeCollection& shapes,
			RigidbodyCollection& rigidbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase)
		{
		}

		// Wake all bodies.
		void WakeAll(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase)
		{
		}

		// Number of islands that can sleep, found in the last step.
		int GetSleepingIslandCount() const
		{
			return 0;
		}

		void Clear()
		{
			setIdPool.Clear();
			setIdPool.Get(); // Get id 0, to prevent the active set id becoming an island set.

		}
	};
}