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

		// Island building scratch, reused every step. Indexed by the body's index in the active set.
		std::vector<uint32_t> parent;          // Union-find: a root points at itself
		std::vector<uint32_t> setSize;         // Union-find: number of bodies under a root (valid at roots)
		std::vector<uint8_t> canSleep;         // Per body, then accumulated at each root: whether the island can sleep

		// Islands found this step, flattened: island k is islandBodies[islandStarts[k] .. islandStarts[k + 1]).
		std::vector<uint32_t> islandBodies;
		std::vector<uint32_t> islandStarts;
		std::vector<int> rootToIsland;
		std::vector<uint32_t> islandCursor;

		std::vector<uint8_t> setMarkedToWake;   // Per set index: already in setsToWake
		std::vector<int> setsToWake;            // Islands to wake this step, each once
		int sleepingIslandCount = 0;            // Islands asleep now

		std::vector<RigidbodyHandle> islandHandles;   // islandBodies as handles: the indices change while bodies are moved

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
						RigidbodyActivity& bodyActivity = activeSet.activity[i];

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

		uint32_t Find(uint32_t i)
		{
			while (parent[i] != i)
			{
				parent[i] = parent[parent[i]]; // Path halving
				i = parent[i];
			}
			return i;
		}

		void Union(uint32_t a, uint32_t b)
		{
			uint32_t rootA = Find(a);
			uint32_t rootB = Find(b);
			if (rootA == rootB)
				return;

			// The smaller set goes under the larger one, which keeps the trees shallow.
			if (setSize[rootA] < setSize[rootB])
				std::swap(rootA, rootB);

			parent[rootB] = rootA;
			setSize[rootA] += setSize[rootB];
		}

		// Index in the active set of a dynamic (non-kinematic) body, or -1 if the body can't join an island.
		static int ActiveDynamicIndex(const RigidbodyCollection& rigidbodies, RigidbodyHandle body)
		{
			if (!body.IsValid())
				return -1;

			const RigidbodyMemoryLocation location = rigidbodies.handleToMemoryLocation[body];
			if (location.GetSetIndex() != 0) // Body already asleep (somehow), we should never reach here.
				return -1;

			const int index = location.GetIndex();
			if (rigidbodies.GetActiveSet().currState[index].invMass == 0.0f) // TODO: Maybe kinematics should sleep too?
				return -1;

			return index;
		}

		static int ActiveDynamicIndex(const RigidbodyCollection& rigidbodies, OwnerHandle owner)
		{
			if (owner.GetOwnerType() != OwnerType::Rigidbody) // TODO: Make softbodies sleep too.
				return -1;

			return ActiveDynamicIndex(rigidbodies, RigidbodyHandle(owner.GetOwnerHandle()));
		}

		void Link(const RigidbodyCollection& rigidbodies, RigidbodyHandle a, RigidbodyHandle b)
		{
			const int indexA = ActiveDynamicIndex(rigidbodies, a);
			const int indexB = ActiveDynamicIndex(rigidbodies, b);
			if (indexA >= 0 && indexB >= 0)
				Union((uint32_t)indexA, (uint32_t)indexB);
		}

		static bool IsKinematic(const RigidbodyCollection& rigidbodies, RigidbodyHandle body)
		{
			if (!body.IsValid())
				return false;

			const RigidbodyMemoryLocation location = rigidbodies.handleToMemoryLocation[body];
			return rigidbodies.bodySets[location.GetSetIndex()].currState[location.GetIndex()].invMass == 0.0f;
		}

		void KeepAwake(const RigidbodyCollection& rigidbodies, OwnerHandle owner)
		{
			const int index = ActiveDynamicIndex(rigidbodies, owner);
			if (index >= 0)
				canSleep[index] = 0;
		}

		template <typename T>
		void LinkJoints(const RigidbodyCollection& rigidbodies, JointSet& joints)
		{
			for (const T& joint : joints.GetTypeSet<T>().joints)
			{
				Link(rigidbodies, joint.bodyA, joint.bodyB);

				// TODO: Wake islands jointed to a kinematic body when it moves, then remove this.
				if (IsKinematic(rigidbodies, joint.bodyA) || IsKinematic(rigidbodies, joint.bodyB))
				{
					KeepAwake(rigidbodies, joint.bodyA);
					KeepAwake(rigidbodies, joint.bodyB);
				}
			}
		}

		// The island's set index if the collider's owner is a sleeping rigidbody, otherwise 0.
		static int SleepingSetOf(const RigidbodyCollection& rigidbodies, const Collider& collider)
		{
			if (collider.owner.GetOwnerType() != OwnerType::Rigidbody)
				return 0;

			return rigidbodies.handleToMemoryLocation[collider.owner.GetOwnerHandle()].GetSetIndex();
		}

		void MarkToWake(const int setIndex)
		{
			if (setIndex <= 0)
				return;

			if (setIndex >= (int)setMarkedToWake.size())
				setMarkedToWake.resize(setIndex + 1, 0);

			if (setMarkedToWake[setIndex])
				return;

			setMarkedToWake[setIndex] = 1;
			setsToWake.push_back(setIndex);
		}

		void WakeMarked(RigidbodyCollection& rigidbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase)
		{
			for (const int setIndex : setsToWake)
			{
				WakeIsland(setIndex, rigidbodies, joints, colliders, broadPhase);
				setMarkedToWake[setIndex] = 0;
			}
			setsToWake.clear();
		}

		// Groups the active rigidbodies into islands (linked by contacts and joints) and keeps the islands
		// whose bodies are all sleep candidates, in islandBodies / islandStarts.
		void FindSleepingIslands(RigidbodyCollection& rigidbodies, JointCollection& joints, NarrowPhase& narrowPhase)
		{
			islandBodies.clear();
			islandStarts.clear();

			RigidbodySet& activeSet = rigidbodies.GetActiveSet();
			const uint32_t bodyCount = activeSet.Size();

			// Nothing can sleep: skip the island building, which is the common case in busy scenes.
			bool anyCandidate = false;
			for (uint32_t i = 0; i < bodyCount && !anyCandidate; i++)
				anyCandidate = activeSet.activity[i].sleepCandidate;

			if (!anyCandidate)
				return;

			// 1. Every body is its own set
			parent.resize(bodyCount);
			setSize.resize(bodyCount);
			canSleep.resize(bodyCount);

			for (uint32_t i = 0; i < bodyCount; i++)
			{
				parent[i] = i;
				setSize[i] = 1;
				canSleep[i] = activeSet.activity[i].sleepCandidate ? 1 : 0;
			}

			// 2. Join bodies linked by contacts (speculative ones too) and joints
			for (const RigidContactManifold& manifold : narrowPhase.GetRigidContacts())
			{
				const int a = ActiveDynamicIndex(rigidbodies, manifold.ownerA);
				const int b = ActiveDynamicIndex(rigidbodies, manifold.ownerB);
				if (a >= 0 && b >= 0)
					Union((uint32_t)a, (uint32_t)b);
			}

			JointSet& jointSet = joints.GetActiveSet();
			LinkJoints<DistanceJoint_RigidRigid>(rigidbodies, jointSet);
			LinkJoints<FixedJoint>(rigidbodies, jointSet);
			LinkJoints<BallJoint>(rigidbodies, jointSet);
			LinkJoints<HingeJoint>(rigidbodies, jointSet);
			LinkJoints<SliderJoint>(rigidbodies, jointSet);

			// 3. Rigidbodies connected to softbodies stay awake, until softbodies can sleep, TODO.
			for (const RigidParticleContact& contact : narrowPhase.GetRigidParticleContacts())
				KeepAwake(rigidbodies, contact.rigidOwner);

			for (const RigidTriangleContact& contact : narrowPhase.GetRigidTriangleContacts())
				KeepAwake(rigidbodies, contact.rigidOwner);

			for (const DistanceJoint_ParticleRigid& joint : jointSet.GetTypeSet<DistanceJoint_ParticleRigid>().joints)
				KeepAwake(rigidbodies, OwnerHandle(joint.body));

			// 4. An island can sleep only if all its bodies can. Accumulated at the root, in place:
			// a non-root entry is only ever read, and the root's own value is already in its entry.
			for (uint32_t i = 0; i < bodyCount; i++)
			{
				const uint32_t root = Find(i);
				canSleep[root] &= canSleep[i];
			}

			// 5. Gather the bodies of the islands that can sleep, grouped by island (a counting sort by root)
			rootToIsland.assign(bodyCount, -1);

			for (uint32_t i = 0; i < bodyCount; i++)
			{
				const uint32_t root = Find(i);
				if (!canSleep[root])
					continue;

				if (rootToIsland[root] < 0)
				{
					rootToIsland[root] = (int)islandStarts.size();
					islandStarts.push_back(0);
				}
				islandStarts[rootToIsland[root]]++;
			}

			// Counts to start offsets, plus the end of the last island
			uint32_t total = 0;
			for (uint32_t& start : islandStarts)
			{
				const uint32_t count = start;
				start = total;
				total += count;
			}
			islandStarts.push_back(total);

			islandBodies.resize(total);
			islandCursor.assign(islandStarts.begin(), islandStarts.end() - 1);

			for (uint32_t i = 0; i < bodyCount; i++)
			{
				const int island = rootToIsland[Find(i)];
				if (island >= 0)
					islandBodies[islandCursor[island]++] = i;
			}
		}

		// -------- Sleeping --------

		void SleepIslands(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase)
		{
			const int islandCount = GetSleepingIslandCount();
			if (islandCount == 0)
				return;

			// Handles first: the active indices change as bodies are removed with swap-back.
			{
				const RigidbodySet& activeSet = rigidbodies.GetActiveSet();
				islandHandles.resize(islandBodies.size());
				for (size_t i = 0; i < islandBodies.size(); i++)
					islandHandles[i] = activeSet.indexToHandle[islandBodies[i]];
			}

			for (int k = 0; k < islandCount; k++)
			{
				const uint32_t start = islandStarts[k];
				const uint32_t end = islandStarts[k + 1];

				// Created before taking any reference into the sets: creating may grow them.
				const int setIndex = setIdPool.Get();
				sleepingIslandCount++;
				RigidbodySet& sleepingSet = rigidbodies.GetOrCreateSet(setIndex, (int)(end - start));
				joints.GetOrCreateSet(setIndex);

				for (uint32_t i = start; i < end; i++)
				{
					const RigidbodyHandle handle = islandHandles[i];
					rigidbodies.MoveToSet(handle, setIndex);

					const int index = rigidbodies.handleToMemoryLocation[handle].GetIndex();

					// Asleep bodies keep no motion: when the island wakes, it starts from rest.
					sleepingSet.vel[index] = RigidbodyVelocity{ Math::Vector3::Zero(), Math::Vector3::Zero() };
					sleepingSet.prevVel[index] = sleepingSet.vel[index];

					// A joint between two bodies of the island is reached twice: the second move does nothing.
					for (const JointHandle joint : sleepingSet.attachedJoints[index])
						joints.MoveToSet(joint, setIndex);


					// Move collider proxies.
					for (const ColliderHandle handle : sleepingSet.attachedColliders[index])
					{
						Collider& col = colliders.colliders[handle];

						BroadPhaseMovedProxy moved;
						col.broadPhaseProxy = broadPhase.MoveToStatic(col.broadPhaseProxy, moved);

						if (moved.moved)
							colliders.colliders[moved.collider].broadPhaseProxy = moved.proxy;
					}
				}
			}
		}

		void WakeIsland(const int setIndex, RigidbodyCollection& rigidbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase)
		{
			RigidbodySet& sleepingSet = rigidbodies.bodySets[setIndex];
			RigidbodySet& activeSet = rigidbodies.GetActiveSet();

			// From the back: removing the last body never swaps another one into its place.
			for (int n = (int)sleepingSet.Size(); n > 0; n--)
			{
				const RigidbodyHandle handle = sleepingSet.indexToHandle[n - 1];
				assert(rigidbodies.handleToMemoryLocation[handle].GetSetIndex() == setIndex);

				rigidbodies.MoveToSet(handle, 0);
				const int index = rigidbodies.handleToMemoryLocation[handle].GetIndex();

				// A woken body has to stay still for the whole threshold again before it can sleep.
				RigidbodyActivity& activity = activeSet.activity[index];
				activity.timestepsUnderThreshold = 0;
				activity.sleepCandidate = false;

				// A joint between two bodies of the island is reached twice: the second move does nothing.
				for (const JointHandle joint : activeSet.attachedJoints[index])
					joints.MoveToSet(joint, 0);

				for (const ColliderHandle colliderHandle : activeSet.attachedColliders[index])
				{
					Collider& col = colliders.colliders[colliderHandle];

					BroadPhaseMovedProxy moved;
					col.broadPhaseProxy = broadPhase.MoveToActive(col.broadPhaseProxy, moved);

					if (moved.moved)
						colliders.colliders[moved.collider].broadPhaseProxy = moved.proxy;
				}
			}

			rigidbodies.ReleaseSet(setIndex);
			joints.ReleaseSet(setIndex);
			setIdPool.Release(setIndex);
			sleepingIslandCount--;
		}

	public:
		ActivityManager()
		{
			setIdPool.Get(); // Get set 0, since it is the active set.
		}

		void UpdateSleepCandidates(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, Collections::ThreadPool& threadPool)
		{
			UpdateRigidbodySleepCandidates(rigidbodies, threadPool);
		}

		void SleepBodies(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase, NarrowPhase& narrowPhase)
		{
			// To do sleeping we need to:
			// 1) Create the connection graph and gather sleeping islands
			// 2) Move sleeping islands to inactive body/constraint sets
			// 3) TODO: Update the broad phase to move the sleeping bodies to the static tree

			if (rigidbodies.GetActiveSet().Size() == 0 && softbodies.GetActiveSet().Size() == 0)
				return;

			FindSleepingIslands(rigidbodies, joints, narrowPhase);

			// Sleep the bodies, by moving them to inactive body/constraint sets.
			SleepIslands(rigidbodies, softbodies, joints, colliders, broadPhase);
		}
	
		// Wake bodies that are candidates for collisions.
		void WakeBodies(const CollisionFilter& collisionFilter, RigidbodyCollection& rigidbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase)
		{
			if (sleepingIslandCount == 0)
				return;

			// Marked first, woken after: waking moves proxies, so the pairs are only read here.
			for (const BroadPhasePair& pair : broadPhase.GetPairs())
			{
				const Collider& colA = colliders.colliders[pair.colA];
				const Collider& colB = colliders.colliders[pair.colB];

				const int setA = SleepingSetOf(rigidbodies, colA);
				const int setB = SleepingSetOf(rigidbodies, colB);
				if (setA == 0 && setB == 0)
					continue;

				if (!collisionFilter.ShouldCollide(pair.colA, colA.owner, pair.colB, colB.owner))
					continue;

				MarkToWake(setA);
				MarkToWake(setB);
			}

			WakeMarked(rigidbodies, joints, colliders, broadPhase);
		}

		// Wake all bodies.
		void WakeAll(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase)
		{
			if (sleepingIslandCount == 0)
				return;

			for (int setIndex = 1; setIndex < (int)rigidbodies.bodySets.size(); setIndex++)
			{
				if (rigidbodies.bodySets[setIndex].Size() > 0)
					MarkToWake(setIndex);
			}

			WakeMarked(rigidbodies, joints, colliders, broadPhase);
		}

		/// Number of islands that can sleep, found in the last step.
		int GetSleepingIslandCount() const
		{
			return islandStarts.empty() ? 0 : (int)islandStarts.size() - 1;
		}

		void Clear()
		{
			setIdPool.Clear();
			setIdPool.Get(); // Get id 0, to prevent the active set id becoming an island set.

			islandBodies.clear();
			islandStarts.clear();
		}
	};
}