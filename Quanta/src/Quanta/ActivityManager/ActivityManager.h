#pragma once

#include <Quanta/Diagnostics/Assert.h>

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/Contacts/ContactConstraintCollection.h>

#include <vector>
#include <algorithm>

namespace Quanta
{
	/// The collections that sleeping and waking move bodies between.
	struct ActivityContext
	{
		RigidbodyCollection& rigidbodies;
		SoftbodyCollection& softbodies;
		JointCollection& joints;
		ColliderCollection& colliders;
		BroadPhase& broadPhase;
		ContactConstraintCollection& contacts;
	};

	/// Called as softbodies leave and enter the active set, so the solver can drop and re-add their constraints.
	struct SoftbodyActivityHooks
	{
		void* context = nullptr;
		void (*onSleep)(void* context, SoftbodyHandle handle) = nullptr;
		void (*onWake)(void* context, SoftbodyHandle handle) = nullptr;
	};

	/// Puts islands of still bodies to sleep and wakes them again.
	/// Every body is a node (dynamic, kinematic and soft alike), and every contact and joint links its two nodes.
	/// An island sleeps when all its nodes are sleep candidates, in its own set in every collection,
	/// and wakes when an awake collider has a contact with it.
	class ActivityManager
	{
	private:
		Collections::IdPool setIdPool;      // Set indices of sleeping islands, the same in every collection. 0 is the active set.
		int sleepingIslandCount = 0;

		// Island building scratch, reused every step. Nodes are the active rigidbodies [0, rigidNodeCount), then the active softbodies.
		uint32_t rigidNodeCount = 0;
		std::vector<uint32_t> parent;       // Union-find: a root points at itself
		std::vector<uint32_t> setSize;      // Union-find: number of nodes under a root
		std::vector<uint8_t> canSleep;      // Per node, then accumulated at each root

		// Islands found this step, flattened: island k is islandNodes[islandStarts[k] .. islandStarts[k + 1]).
		std::vector<uint32_t> islandNodes;
		std::vector<uint32_t> islandStarts;
		std::vector<int> rootToIsland;
		std::vector<uint32_t> islandCursor;
		std::vector<OwnerHandle> islandOwners;   // islandNodes as handles: the indices change while bodies are moved

		std::vector<int> islandSetIndex;                                // Per island found this step: its sleeping set
		std::vector<std::pair<ContactConstraintHandle, int>> islandContacts;   // Active rigid contacts of sleeping islands, with their island

		// Waking
		std::vector<uint8_t> setMarkedToWake;   // Per set index: already in setsToWake
		std::vector<int> setsToWake;

		SoftbodyActivityHooks softbodyHooks;

		// ----- Activity -----

		// Ends the still window: the body moved too far from its reference, which restarts from where it is now.
		static void Restart(BodyActivity& activity)
		{
			activity.stillTime = 0.0f;
			activity.sleepCandidate = false;
		}

		// Adds this step to the still window, and marks the body a candidate once it has been still long enough.
		static void StayStill(BodyActivity& activity, const float dt)
		{
			activity.stillTime += dt;
			activity.sleepCandidate = activity.stillTime >= activity.sleepTime;
		}

		// A rigidbody: how far its centre of mass moved since the reference, plus how far its rotation moved a point at its radius of gyration.
		static void UpdateActivity(BodyActivity& activity, const RigidbodyState& state, const RigidbodyVelocity& velocity, const float dt)
		{
			const float allowed = activity.sleepVelocityThreshold * activity.sleepTime;

			// Kinematic: no mass to measure a radius by, and no solver jitter in the velocity it was given.
			if (state.invMass == 0.0f)
			{
				if (velocity.linearVel.LengthSqr() + velocity.angularVel.LengthSqr() > activity.sleepVelocityThreshold * activity.sleepVelocityThreshold)
					Restart(activity);
				else
					StayStill(activity, dt);
				return;
			}

			if (!activity.hasReference)
			{
				activity.referencePosition = state.position;
				activity.referenceRotation = state.rotation;
				activity.hasReference = true;
				Restart(activity);
				return;
			}

			// The largest principal moment over the mass: a point that far from the centre moves angle * radius.
			const float minInvInertia = std::min(state.invInertia.x, std::min(state.invInertia.y, state.invInertia.z));
			const float radiusSqr = minInvInertia > 0.0f ? state.invMass / minInvInertia : 0.0f;

			const Math::Quaternion turn = state.rotation * activity.referenceRotation.Conjugate();
			const float halfSinSqr = turn.x * turn.x + turn.y * turn.y + turn.z * turn.z;   // sin(angle / 2)^2, angle ~ 2 sin(angle / 2)

			const float moved = (state.position - activity.referencePosition).Length() + 2.0f * std::sqrt(halfSinSqr * radiusSqr);
			if (moved > allowed)
			{
				activity.referencePosition = state.position;
				activity.referenceRotation = state.rotation;
				Restart(activity);
				return;
			}

			StayStill(activity, dt);
		}

		// A softbody: the farthest any particle moved from its reference. References are taken again whenever one moves too far.
		static void UpdateActivity(BodyActivity& activity, Softbody& body, const float dt)
		{
			const float allowed = activity.sleepVelocityThreshold * activity.sleepTime;
			const size_t count = body.particles.size();

			bool moved = !activity.hasReference || body.sleepReference.size() != count;
			for (size_t p = 0; p < count && !moved; p++)
				moved = (body.particles[p].pos - body.sleepReference[p]).LengthSqr() > allowed * allowed;

			if (moved)
			{
				body.sleepReference.resize(count);
				for (size_t p = 0; p < count; p++)
					body.sleepReference[p] = body.particles[p].pos;

				activity.hasReference = true;
				Restart(activity);
				return;
			}

			StayStill(activity, dt);
		}

		// A woken body has to stay still for the whole sleep time again, from where it is when it wakes.
		static void ResetActivity(BodyActivity& activity)
		{
			activity.hasReference = false;
			Restart(activity);
		}

		// ----- Nodes -----

		static int RigidNode(const RigidbodyCollection& rigidbodies, const RigidbodyHandle body)
		{
			if (!body.IsValid())
				return -1;

			const RigidbodyMemoryLocation location = rigidbodies.handleToMemoryLocation[body];
			return location.GetSetIndex() == 0 ? location.GetIndex() : -1;
		}

		int SoftNode(const SoftbodyCollection& softbodies, const SoftbodyHandle body) const
		{
			if (!body.IsValid())
				return -1;

			const SoftbodyMemoryLocation location = softbodies.handleToMemoryLocation[body];
			return location.GetSetIndex() == 0 ? (int)rigidNodeCount + location.GetIndex() : -1;
		}

		// The node of an awake body, or -1 for a static collider or a body that is asleep.
		int NodeOf(const ActivityContext& context, const OwnerHandle owner) const
		{
			switch (owner.GetOwnerType())
			{
			case OwnerType::Rigidbody: return RigidNode(context.rigidbodies, RigidbodyHandle(owner.GetOwnerHandle()));
			case OwnerType::Softbody:  return SoftNode(context.softbodies, SoftbodyHandle(owner.GetOwnerHandle()));
			default:                   return -1;
			}
		}

		// The set of a collider's owner: 0 when awake or static.
		static int SetOf(const ActivityContext& context, const OwnerHandle owner)
		{
			switch (owner.GetOwnerType())
			{
			case OwnerType::Rigidbody: return context.rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()].GetSetIndex();
			case OwnerType::Softbody:  return context.softbodies.handleToMemoryLocation[owner.GetOwnerHandle()].GetSetIndex();
			default:                   return 0;
			}
		}

		// ----- Union-find -----

		uint32_t Find(uint32_t i)
		{
			while (parent[i] != i)
			{
				parent[i] = parent[parent[i]];   // Path halving
				i = parent[i];
			}
			return i;
		}

		// Joins the islands of two nodes. -1 (static, world, asleep) links nothing.
		void Link(const int a, const int b)
		{
			if (a < 0 || b < 0)
				return;

			uint32_t rootA = Find((uint32_t)a);
			uint32_t rootB = Find((uint32_t)b);
			if (rootA == rootB)
				return;

			// The smaller set goes under the larger one, which keeps the trees shallow.
			if (setSize[rootA] < setSize[rootB])
				std::swap(rootA, rootB);

			parent[rootB] = rootA;
			setSize[rootA] += setSize[rootB];
		}

		template <typename T>
		void LinkRigidJoints(const ActivityContext& context, JointSet& joints)
		{
			for (const T& joint : joints.GetTypeSet<T>().joints)
				Link(RigidNode(context.rigidbodies, joint.bodyA), RigidNode(context.rigidbodies, joint.bodyB));
		}

		// ----- Islands -----

		int FoundIslandCount() const
		{
			return islandStarts.empty() ? 0 : (int)islandStarts.size() - 1;
		}

		// Groups the awake bodies into islands (linked by the last substep's contacts and by joints)
		// and keeps the islands whose nodes are all sleep candidates, in islandNodes / islandStarts.
		void BuildIslands(const ActivityContext& context, ContactConstraintCollection& contactConstraints)
		{
			islandNodes.clear();
			islandStarts.clear();

			const RigidbodySet& rigidSet = context.rigidbodies.GetActiveSet();
			const SoftbodySet& softSet = context.softbodies.GetActiveSet();

			rigidNodeCount = rigidSet.Size();
			const uint32_t nodeCount = rigidNodeCount + softSet.Size();

			// Nothing can sleep: skip the island building, the common case in busy scenes.
			bool anyCandidate = false;
			for (uint32_t i = 0; i < rigidSet.Size() && !anyCandidate; i++)
				anyCandidate = rigidSet.activity[i].sleepCandidate;
			for (uint32_t i = 0; i < softSet.Size() && !anyCandidate; i++)
				anyCandidate = softSet.activity[i].sleepCandidate;

			if (!anyCandidate)
				return;

			// 1. Every node is its own set
			parent.resize(nodeCount);
			setSize.resize(nodeCount);
			canSleep.resize(nodeCount);

			for (uint32_t i = 0; i < nodeCount; i++)
			{
				parent[i] = i;
				setSize[i] = 1;
				canSleep[i] = (i < rigidNodeCount ? rigidSet.activity[i].sleepCandidate : softSet.activity[i - rigidNodeCount].sleepCandidate) ? 1 : 0;
			}

			// 2. Contacts link their two bodies
			ContactConstraintSet& activeContactSet = contactConstraints.GetActiveSet();

			for (const RigidRigidContactConstraint& contact : activeContactSet.GetTypeSet<RigidRigidContactConstraint>().constraints)
				Link(NodeOf(context, contact.ownerA), NodeOf(context, contact.ownerB));

			for (const RigidRigidNonConvexContactConstraint& contact : activeContactSet.GetTypeSet<RigidRigidNonConvexContactConstraint>().constraints)
				Link(NodeOf(context, contact.ownerA), NodeOf(context, contact.ownerB));

			for (const RigidParticleContactConstraint& contact : activeContactSet.GetTypeSet<RigidParticleContactConstraint>().constraints)
				Link(SoftNode(context.softbodies, contact.softbody), NodeOf(context, contact.rigidOwner));

			for (const RigidSegmentContactConstraint& contact : activeContactSet.GetTypeSet<RigidSegmentContactConstraint>().constraints)
				Link(SoftNode(context.softbodies, contact.softbody), NodeOf(context, contact.rigidOwner));

			for (const RigidTriangleContactConstraint& contact : activeContactSet.GetTypeSet<RigidTriangleContactConstraint>().constraints)
				Link(SoftNode(context.softbodies, contact.softbody), NodeOf(context, contact.rigidOwner));

			for (const ParticleTriangleContactConstraint& contact : activeContactSet.GetTypeSet<ParticleTriangleContactConstraint>().constraints)
				Link(SoftNode(context.softbodies, contact.bodyA), SoftNode(context.softbodies, contact.bodyB));

			for (const ParticleSegmentContactConstraint& contact : activeContactSet.GetTypeSet<ParticleSegmentContactConstraint>().constraints)
				Link(SoftNode(context.softbodies, contact.bodyA), SoftNode(context.softbodies, contact.bodyB));

			for (const ParticleParticleContactConstraint& contact : activeContactSet.GetTypeSet<ParticleParticleContactConstraint>().constraints)
				Link(SoftNode(context.softbodies, contact.bodyA), SoftNode(context.softbodies, contact.bodyB));

			for (const SegmentSegmentContactConstraint& contact : activeContactSet.GetTypeSet<SegmentSegmentContactConstraint>().constraints)
				Link(SoftNode(context.softbodies, contact.bodyA), SoftNode(context.softbodies, contact.bodyB));

			// 3. Joints link their two bodies. The world end of a joint is no node.
			JointSet& joints = context.joints.GetActiveSet();
			LinkRigidJoints<DistanceJoint_RigidRigid>(context, joints);
			LinkRigidJoints<FixedJoint>(context, joints);
			LinkRigidJoints<BallJoint>(context, joints);
			LinkRigidJoints<HingeJoint>(context, joints);
			LinkRigidJoints<SliderJoint>(context, joints);

			for (const DistanceJoint_ParticleRigid& joint : joints.GetTypeSet<DistanceJoint_ParticleRigid>().joints)
				Link(SoftNode(context.softbodies, joint.softbody), RigidNode(context.rigidbodies, joint.body));

			for (const DistanceJoint_ParticleParticle& joint : joints.GetTypeSet<DistanceJoint_ParticleParticle>().joints)
				Link(SoftNode(context.softbodies, joint.softbodyA), SoftNode(context.softbodies, joint.softbodyB));

			// 4. An island can sleep only if all its nodes can. Accumulated at the root, in place:
			// a non-root entry is only ever read, and the root's own value is already in its entry.
			for (uint32_t i = 0; i < nodeCount; i++)
			{
				const uint32_t root = Find(i);
				canSleep[root] &= canSleep[i];
			}

			// 5. Gather the nodes of the islands that can sleep, grouped by island (a counting sort by root)
			rootToIsland.assign(nodeCount, -1);

			for (uint32_t i = 0; i < nodeCount; i++)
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

			islandNodes.resize(total);
			islandCursor.assign(islandStarts.begin(), islandStarts.end() - 1);

			for (uint32_t i = 0; i < nodeCount; i++)
			{
				const int island = rootToIsland[Find(i)];
				if (island >= 0)
					islandNodes[islandCursor[island]++] = i;
			}
		}

		// ----- Sleeping -----

		static void MoveJoints(ActivityContext& context, const std::vector<JointHandle>& attached, const int setIndex)
		{
			// A joint between two bodies of the island is reached twice: the second move does nothing.
			for (const JointHandle joint : attached)
				context.joints.MoveToSet(joint, setIndex);
		}

		static void SleepRigidbody(ActivityContext& context, const RigidbodyHandle handle, const int setIndex)
		{
			context.rigidbodies.MoveToSet(handle, setIndex);

			RigidbodySet& set = context.rigidbodies.bodySets[setIndex];
			const int index = context.rigidbodies.handleToMemoryLocation[handle].GetIndex();

			// Asleep bodies keep no motion: when the island wakes, it starts from rest.
			set.vel[index] = RigidbodyVelocity{ Math::Vector3::Zero(), Math::Vector3::Zero() };
			set.prevVel[index] = set.vel[index];
			set.prevPose[index] = Math::Pose(set.currState[index].position, set.currState[index].rotation);

			MoveJoints(context, set.attachedJoints[index], setIndex);
			context.colliders.MoveColliders(set.attachedColliders[index], context.broadPhase, true);
		}

		void SleepSoftbody(ActivityContext& context, const SoftbodyHandle handle, const int setIndex)
		{
			if (softbodyHooks.onSleep != nullptr)
				softbodyHooks.onSleep(softbodyHooks.context, handle);

			context.softbodies.MoveToSet(handle, setIndex);

			Softbody& body = context.softbodies.bodySets[setIndex].bodies[context.softbodies.handleToMemoryLocation[handle].GetIndex()];
			body.StopMotion();

			MoveJoints(context, body.attachedJoints, setIndex);
			context.colliders.MoveColliders(body.attachedColliders, context.broadPhase, true);
		}

		// Moves each island found this step into its own set in every collection, and its colliders to the static tree.
		void SleepIslands(ActivityContext& context)
		{
			const int islandCount = FoundIslandCount();
			if (islandCount == 0)
				return;

			// Handles first: the active indices change as bodies are removed with swap-back.
			{
				const RigidbodySet& rigidSet = context.rigidbodies.GetActiveSet();
				const SoftbodySet& softSet = context.softbodies.GetActiveSet();

				islandOwners.resize(islandNodes.size());
				for (size_t i = 0; i < islandNodes.size(); i++)
				{
					const uint32_t node = islandNodes[i];
					islandOwners[i] = node < rigidNodeCount ? OwnerHandle(rigidSet.indexToHandle[node]) : OwnerHandle(softSet.indexToHandle[node - rigidNodeCount]);
				}
			}

			// The rigid contacts of the sleeping islands, while the node indices are still valid.
			// A contact links its two bodies, so both are in the same island, or one of them is static.
			{
				islandContacts.clear();

				{
					const ContactConstraintTypeSet<RigidRigidContactConstraint>& rigid = context.contacts.GetActiveSet().GetTypeSet<RigidRigidContactConstraint>();

					for (size_t i = 0; i < rigid.constraints.size(); i++)
					{
						const RigidRigidContactConstraint& contact = rigid.constraints[i];

						int node = NodeOf(context, contact.ownerA);
						if (node < 0)
							node = NodeOf(context, contact.ownerB);
						if (node < 0)
							continue;

						const int island = rootToIsland[Find((uint32_t)node)];
						if (island >= 0)
							islandContacts.emplace_back(rigid.indexToHandle[i], island);
					}
				}

				{
					const ContactConstraintTypeSet<RigidRigidNonConvexContactConstraint>& rigid = context.contacts.GetActiveSet().GetTypeSet<RigidRigidNonConvexContactConstraint>();

					for (size_t i = 0; i < rigid.constraints.size(); i++)
					{
						const RigidRigidNonConvexContactConstraint& contact = rigid.constraints[i];

						int node = NodeOf(context, contact.ownerA);
						if (node < 0)
							node = NodeOf(context, contact.ownerB);
						if (node < 0)
							continue;

						const int island = rootToIsland[Find((uint32_t)node)];
						if (island >= 0)
							islandContacts.emplace_back(rigid.indexToHandle[i], island);
					}
				}
			}

			islandSetIndex.resize(islandCount);

			for (int k = 0; k < islandCount; k++)
			{
				const uint32_t start = islandStarts[k];
				const uint32_t end = islandStarts[k + 1];

				// Created before any body moves: creating may grow the collections' set arrays.
				const int setIndex = setIdPool.Get();
				context.rigidbodies.GetOrCreateSet(setIndex, 0);
				context.softbodies.GetOrCreateSet(setIndex, 0);
				context.joints.GetOrCreateSet(setIndex);
				context.contacts.GetOrCreateSet(setIndex);
				islandSetIndex[k] = setIndex;
				sleepingIslandCount++;

				for (uint32_t i = start; i < end; i++)
				{
					const OwnerHandle owner = islandOwners[i];
					if (owner.GetOwnerType() == OwnerType::Rigidbody)
						SleepRigidbody(context, RigidbodyHandle(owner.GetOwnerHandle()), setIndex);
					else
						SleepSoftbody(context, SoftbodyHandle(owner.GetOwnerHandle()), setIndex);
				}

				// Contacts last, by handle: their active indices change as they're moved.
				for (const auto& [handle, island] : islandContacts)
					context.contacts.MoveToSet(handle, islandSetIndex[island]);
			}
		}

		// ----- Waking -----

		// Moves a sleeping island back to the active sets: its bodies, their joints, and their colliders to the active tree.
		void WakeIsland(ActivityContext& context, const int setIndex)
		{
			QT_ASSERT(setIndex > 0, "Set 0 is the active set, it can't be woken");

			// From the back: removing the last body never swaps another one into its place.
			{
				RigidbodySet& sleeping = context.rigidbodies.bodySets[setIndex];
				RigidbodySet& active = context.rigidbodies.GetActiveSet();

				for (int n = (int)sleeping.Size(); n > 0; n--)
				{
					const RigidbodyHandle handle = sleeping.indexToHandle[n - 1];
					context.rigidbodies.MoveToSet(handle, 0);
					const int index = context.rigidbodies.handleToMemoryLocation[handle].GetIndex();

					ResetActivity(active.activity[index]);
					MoveJoints(context, active.attachedJoints[index], 0);
					context.colliders.MoveColliders(active.attachedColliders[index], context.broadPhase, false);
				}
			}

			{
				SoftbodySet& sleeping = context.softbodies.bodySets[setIndex];
				SoftbodySet& active = context.softbodies.GetActiveSet();

				for (int n = (int)sleeping.Size(); n > 0; n--)
				{
					const SoftbodyHandle handle = sleeping.indexToHandle[n - 1];
					context.softbodies.MoveToSet(handle, 0);
					const int index = context.softbodies.handleToMemoryLocation[handle].GetIndex();

					if (softbodyHooks.onWake != nullptr)
						softbodyHooks.onWake(softbodyHooks.context, handle);

					ResetActivity(active.activity[index]);
					MoveJoints(context, active.bodies[index].attachedJoints, 0);
					context.colliders.MoveColliders(active.bodies[index].attachedColliders, context.broadPhase, false);
				}
			}

			if (setIndex < (int)context.contacts.constraintSets.size())
			{
				{
					ContactConstraintTypeSet<RigidRigidContactConstraint>& sleeping =
						context.contacts.constraintSets[setIndex].GetTypeSet<RigidRigidContactConstraint>();

					for (int n = (int)sleeping.Size(); n > 0; n--)
						context.contacts.MoveToSet(sleeping.indexToHandle[n - 1], 0);
				}

				{
					ContactConstraintTypeSet<RigidRigidNonConvexContactConstraint>& sleeping =
						context.contacts.constraintSets[setIndex].GetTypeSet<RigidRigidNonConvexContactConstraint>();

					for (int n = (int)sleeping.Size(); n > 0; n--)
						context.contacts.MoveToSet(sleeping.indexToHandle[n - 1], 0);
				}
			}

			context.rigidbodies.ReleaseSet(setIndex);
			context.softbodies.ReleaseSet(setIndex);
			context.joints.ReleaseSet(setIndex);
			if (setIndex < (int)context.contacts.constraintSets.size())
				context.contacts.ReleaseSet(setIndex);

			setIdPool.Release(setIndex);
			sleepingIslandCount--;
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

		bool IsMarked(const int setIndex) const
		{
			return setIndex < (int)setMarkedToWake.size() && setMarkedToWake[setIndex];
		}

		void WakeMarked(ActivityContext& context)
		{
			for (const int setIndex : setsToWake)
			{
				WakeIsland(context, setIndex);
				setMarkedToWake[setIndex] = 0;
			}
			setsToWake.clear();
		}

	public:
		ActivityManager()
		{
			setIdPool.Get();   // Set 0 is the active set
		}

		void SetSoftbodyHooks(const SoftbodyActivityHooks& hooks)
		{
			softbodyHooks = hooks;
		}

		// End of a step: how long each awake body has stayed close to where it went still.
		void UpdateSleepCandidates(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, const float dt, Collections::ThreadPool& threadPool)
		{
			RigidbodySet& rigidSet = rigidbodies.GetActiveSet();
			Utilities::ParallelFor(threadPool, (int)rigidSet.Size(), 256, [&](int start, int end, int worker, int)
				{
					for (int i = start; i < end; i++)
						UpdateActivity(rigidSet.activity[i], rigidSet.currState[i], rigidSet.vel[i], dt);
				});

			SoftbodySet& softSet = softbodies.GetActiveSet();
			Utilities::ParallelFor(threadPool, (int)softSet.Size(), 1, [&](int start, int end, int worker, int)
				{
					for (int i = start; i < end; i++)
						UpdateActivity(softSet.activity[i], softSet.bodies[i], dt);
				});
		}

		// End of a step: puts every island whose bodies are all sleep candidates to sleep.
		void SleepBodies(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase, ContactConstraintCollection& contactConstraints)
		{
			ActivityContext context = { rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints };

			BuildIslands(context, contactConstraints);
			SleepIslands(context);
		}

		// After the narrow phase, all sleeping colliders that are colliding with active objects are woken up.
		// Returns true if any islands woke
		bool WakeBodies(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase, ContactConstraintCollection& contactConstraints)
		{
			if (sleepingIslandCount == 0)
				return false;

			ActivityContext context = { rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints };

			ContactConstraintSet& activeContacts = contactConstraints.GetActiveSet();

			for (const RigidRigidContactConstraint& contact : activeContacts.GetTypeSet<RigidRigidContactConstraint>().constraints)
			{
				MarkToWake(SetOf(context, contact.ownerA));
				MarkToWake(SetOf(context, contact.ownerB));
			}

			for (const RigidRigidNonConvexContactConstraint& contact : activeContacts.GetTypeSet<RigidRigidNonConvexContactConstraint>().constraints)
			{
				MarkToWake(SetOf(context, contact.ownerA));
				MarkToWake(SetOf(context, contact.ownerB));
			}

			for (const RigidParticleContactConstraint& contact : activeContacts.GetTypeSet<RigidParticleContactConstraint>().constraints)
			{
				MarkToWake(SetOf(context, OwnerHandle(contact.softbody)));
				MarkToWake(SetOf(context, contact.rigidOwner));
			}

			for (const RigidSegmentContactConstraint& contact : activeContacts.GetTypeSet<RigidSegmentContactConstraint>().constraints)
			{
				MarkToWake(SetOf(context, OwnerHandle(contact.softbody)));
				MarkToWake(SetOf(context, contact.rigidOwner));
			}

			for (const RigidTriangleContactConstraint& contact : activeContacts.GetTypeSet<RigidTriangleContactConstraint>().constraints)
			{
				MarkToWake(SetOf(context, OwnerHandle(contact.softbody)));
				MarkToWake(SetOf(context, contact.rigidOwner));
			}

			for (const ParticleTriangleContactConstraint& contact : activeContacts.GetTypeSet<ParticleTriangleContactConstraint>().constraints)
			{
				MarkToWake(SetOf(context, OwnerHandle(contact.bodyA)));
				MarkToWake(SetOf(context, OwnerHandle(contact.bodyB)));
			}

			for (const ParticleSegmentContactConstraint& contact : activeContacts.GetTypeSet<ParticleSegmentContactConstraint>().constraints)
			{
				MarkToWake(SetOf(context, OwnerHandle(contact.bodyA)));
				MarkToWake(SetOf(context, OwnerHandle(contact.bodyB)));
			}

			for (const ParticleParticleContactConstraint& contact : activeContacts.GetTypeSet<ParticleParticleContactConstraint>().constraints)
			{
				MarkToWake(SetOf(context, OwnerHandle(contact.bodyA)));
				MarkToWake(SetOf(context, OwnerHandle(contact.bodyB)));
			}

			for (const SegmentSegmentContactConstraint& contact : activeContacts.GetTypeSet<SegmentSegmentContactConstraint>().constraints)
			{
				MarkToWake(SetOf(context, OwnerHandle(contact.bodyA)));
				MarkToWake(SetOf(context, OwnerHandle(contact.bodyB)));
			}

			const bool anyWoken = !setsToWake.empty();
			WakeMarked(context);
			return anyWoken;
		}

		// Wakes every sleeping island, when sleeping is turned off.
		void WakeAll(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase, ContactConstraintCollection& contactConstraints)
		{
			if (sleepingIslandCount == 0)
				return;

			ActivityContext context = { rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints };

			for (int setIndex = 1; setIndex < (int)context.rigidbodies.bodySets.size(); setIndex++)
			{
				if (context.rigidbodies.bodySets[setIndex].Size() > 0 || context.softbodies.bodySets[setIndex].Size() > 0)
					MarkToWake(setIndex);
			}

			WakeMarked(context);
		}

		// Wakes all marked bodies
		void WakeMarked(RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase, ContactConstraintCollection& contactConstraints)
		{
			ActivityContext context = { rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints };
			WakeMarked(context);
		}

		// Marks a body for waking at the start of the next timestep.
		void MarkToWake(RigidbodyHandle body, RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase, ContactConstraintCollection& contactConstraints)
		{
			ActivityContext context = { rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints };

			ResetActivity(rigidbodies.GetInternalActivity(body));
			MarkToWake(SetOf(context, OwnerHandle(body)));
		}

		// Marks a body for waking at the start of the next timestep.
		void MarkToWake(SoftbodyHandle body, RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, JointCollection& joints, ColliderCollection& colliders, BroadPhase& broadPhase, ContactConstraintCollection& contactConstraints)
		{
			ActivityContext context = { rigidbodies, softbodies, joints, colliders, broadPhase, contactConstraints };

			ResetActivity(softbodies.GetInternalActivity(body));
			MarkToWake(SetOf(context, OwnerHandle(body)));
		}

		// Number of islands asleep now.
		int GetSleepingIslandCount() const
		{
			return sleepingIslandCount;
		}

		void Clear()
		{
			setIdPool.Clear();
			setIdPool.Get();   // Set 0 is the active set

			sleepingIslandCount = 0;
			islandNodes.clear();
			islandStarts.clear();
			setsToWake.clear();
			setMarkedToWake.clear();
		}
	};
}