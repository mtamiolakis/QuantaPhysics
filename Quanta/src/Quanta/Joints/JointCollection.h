#pragma once

#include <QUANTA_API.h>

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Joints/JointMemoryLocation.h>
#include <Quanta/Joints/JointSet.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/Joint.h>
#include <Quanta/Joints/JointEvents.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>

#include <Quanta/Collisions/CollisionFilter.h>

// Descriptions
#include <Quanta/Joints/Descriptions/DistanceJointDescription.h>
#include <Quanta/Joints/Descriptions/FixedJointDescription.h>
#include <Quanta/Joints/Descriptions/BallJointDescription.h>
#include <Quanta/Joints/Descriptions/HingeJointDescription.h>
#include <Quanta/Joints/Descriptions/SliderJointDescription.h>

// Refs

#include <Quanta/Diagnostics/Assert.h>
#include <algorithm>

namespace Quanta
{

	// Called when a joint enters the active set (added, or woken up) and before it leaves it (removed, or falling asleep).
	struct JointHooks
	{
		void* context = nullptr;
		void (*onActivated)(void* context, JointHandle handle) = nullptr;
		void (*onDeactivating)(void* context, JointHandle handle) = nullptr;
	};

	class QUANTA_API JointCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

		JointHooks hooks;

		std::vector<JointHandle> dirtyJoints;   // Joints whose values changed since the last step
		std::vector<uint8_t> isDirty;           // By joint handle

		std::vector<JointBreakEvent> breakEvents;

		void NotifyActivated(const JointHandle handle)
		{
			if (hooks.onActivated != nullptr)
				hooks.onActivated(hooks.context, handle);
		}

		void NotifyDeactivating(const JointHandle handle)
		{
			if (hooks.onDeactivating != nullptr)
				hooks.onDeactivating(hooks.context, handle);
		}

		void SaveHandleToMemoryLocationMapping(JointHandle handle, JointMemoryLocation memLoc)
		{
			const size_t index = (size_t)(int)handle;

			// Ensure size
			if (index >= handleToMemoryLocation.size())
			{
				handleToMemoryLocation.resize(index + 1);
			}

			handleToMemoryLocation[index] = memLoc;
		}

	public:
		std::vector<JointMemoryLocation> handleToMemoryLocation;

		std::vector<JointSet> jointSets;

		JointCollection()
		{
			idPool = {};
			handleToMemoryLocation = {};

			// For now use 1 set. In the future we will create more for inactive.
			jointSets = {};
			jointSets.push_back(JointSet());
		}

		void SetHooks(const JointHooks& newHooks) { hooks = newHooks; }

		// The last step's events, valid until the next step.
		JointEvents GetEvents() const { return { breakEvents }; }

		// From the solver, adds the events.
		void AddBreakEvent(const JointHandle handle) { breakEvents.push_back({ handle }); }
		void ClearEvents() { breakEvents.clear(); }

		// Marks a joint as changed: it's copied into the solver once, at the start of the next step.
		void MarkDirty(const JointHandle handle)
		{
			const size_t index = (size_t)(int)handle;
			if (index >= isDirty.size())
				isDirty.resize(index + 1, 0);

			if (isDirty[index] != 0)
				return;

			isDirty[index] = 1;
			dirtyJoints.push_back(handle);
		}

		// Calls f(handle) for each joint that still exists and changed since the last call.
		template <typename F>
		void FlushDirty(F&& f)
		{
			for (const JointHandle handle : dirtyJoints)
			{
				isDirty[(size_t)(int)handle] = 0;
				if (JointExists(handle))
					f(handle);
			}

			dirtyJoints.clear();
		}

		// The joint, for changing it.
		template <typename T>
		T& EditJoint(const JointHandle handle)
		{
			MarkDirty(handle);
			return GetInternalJoint<T>(handle);
		}

		JointSet& GetActiveSet()
		{
			return jointSets[0];
		}

		const JointSet& GetActiveSet() const
		{
			return jointSets[0];
		}

		JointSet& GetOrCreateSet(int setIndex)
		{
			while ((int)jointSets.size() <= setIndex)
				jointSets.emplace_back();

			return jointSets[setIndex];
		}

		void ReleaseSet(int setIndex)
		{
			jointSets[setIndex].Clear();

			// TODO: If needed, also shrink memory of the set.
		}

		template <typename T>
		T& GetInternalJoint(JointHandle handle)
		{
			JointMemoryLocation memLoc = handleToMemoryLocation[handle];
			return jointSets[memLoc.GetSetIndex()].GetTypeSet<T>().joints[memLoc.GetIndex()];
		}

		// Adds the joint. Also adds the joint to the lookup arrays on each affected body.
		JointHandle Add(const DistanceJointDescription& desc, SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			using Kind = DistanceJointEnd::Kind;

			JointSet& activeSet = GetActiveSet();
			JointHandle handle = JointHandle(idPool.Get());

			const DistanceJointEnd& a = desc.GetEnd();
			const DistanceJointEnd& b = desc.GetConnectedEnd();
			const DistanceJointSettings settings = { desc.minDistance, desc.maxDistance, desc.compliance, desc.damping };

			// Rigid anchors are given relative to the body's origin: the solver works in the mass frame. World anchors stay as they are.
			auto anchorOf = [&](const DistanceJointEnd& end)
				{
					return end.kind == Kind::Rigidbody ? rigidbodies.GetInternalLocalMassPose(end.rigidbody).WorldToLocal(end.anchor) : end.anchor;
				};
			auto rigidOf = [](const DistanceJointEnd& end)
				{
					return end.kind == Kind::Rigidbody ? end.rigidbody : RigidbodyHandle(-1);
				};

			// The description always puts a particle or a body on end A (see its constructor).
			OwnerHandle ownerA, ownerB;
			JointType type;
			int indexInTypeSet;

			if (a.kind == Kind::Particle && b.kind == Kind::Particle)
			{
				DistanceJoint_ParticleParticle joint = { a.softbody, a.particle, b.softbody, b.particle, settings };
				joint.breakLimits = { desc.breakForce, desc.breakTorque };
				indexInTypeSet = activeSet.GetTypeSet<DistanceJoint_ParticleParticle>().Add(joint, handle);
				type = JointType::DistanceParticleParticle;

				softbodies.AddAttachedJoint(a.softbody, handle);
				softbodies.AddAttachedJoint(b.softbody, handle);
				ownerA = OwnerHandle(a.softbody);
				ownerB = OwnerHandle(b.softbody);
			}
			else if (a.kind == Kind::Particle)
			{
				const RigidbodyHandle body = rigidOf(b);
				DistanceJoint_ParticleRigid joint = { a.softbody, a.particle, body, anchorOf(b), settings };
				joint.breakLimits = { desc.breakForce, desc.breakTorque };
				indexInTypeSet = activeSet.GetTypeSet<DistanceJoint_ParticleRigid>().Add(joint, handle);
				type = JointType::DistanceParticleRigid;

				softbodies.AddAttachedJoint(a.softbody, handle);
				ownerA = OwnerHandle(a.softbody);
				if (body.IsValid())
				{
					rigidbodies.AddAttachedJoint(body, handle);
					ownerB = OwnerHandle(body);
				}
			}
			else
			{
				QT_ASSERT(a.kind == Kind::Rigidbody, "Unsupported distance joint ends: expected a rigidbody here");
				const RigidbodyHandle bodyB = rigidOf(b);
				DistanceJoint_RigidRigid joint = { a.rigidbody, anchorOf(a), bodyB, anchorOf(b), settings };
				joint.breakLimits = { desc.breakForce, desc.breakTorque };
				indexInTypeSet = activeSet.GetTypeSet<DistanceJoint_RigidRigid>().Add(joint, handle);
				type = JointType::DistanceRigidRigid;

				rigidbodies.AddAttachedJoint(a.rigidbody, handle);
				ownerA = OwnerHandle(a.rigidbody);
				if (bodyB.IsValid())
				{
					rigidbodies.AddAttachedJoint(bodyB, handle);
					ownerB = OwnerHandle(bodyB);
				}
			}

			SaveHandleToMemoryLocationMapping(handle, JointMemoryLocation(0, (int)type, indexInTypeSet));

			// A joint to the world has no pair to filter.
			if (!desc.enableCollision && ownerB.GetOwnerType() != OwnerType::None)
				collisionFilter.DisableJointCollisions(handle, ownerA, ownerB);

			NotifyActivated(handle);
			return handle;
		}

		JointHandle Add(const FixedJointDescription& desc, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			JointSet& activeSet = GetActiveSet();

			JointHandle handle = JointHandle(idPool.Get());

			// Construct internal joint
			// Anchor was expressed in the frame of the rigidbody origin. Convert it to mass frame.
			RigidbodyHandle body = desc.GetBody();
			RigidbodyHandle connectedBody = desc.GetConnectedBody(); // May be invalid if we have fixed joint with world pose.

			QT_ASSERT(body.IsValid(), "A joint needs a valid body");

			const Math::Pose anchor = rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetInternalLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor(); // If connected body exists, convert otherwise the anchor is given in world space.

			FixedJoint joint = { body, anchor, connectedBody, connectedAnchor, desc.GetCompliance(), desc.damping };
			joint.breakLimits = { desc.breakForce, desc.breakTorque };

			// Add joint
			int indexInTypeSet = activeSet.GetTypeSet<FixedJoint>().Add(joint, handle);
			JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::FixedJoint, indexInTypeSet);
			SaveHandleToMemoryLocationMapping(handle, memLoc);
			
			rigidbodies.AddAttachedJoint(body, handle);
			if(connectedBody.IsValid()) 
				rigidbodies.AddAttachedJoint(connectedBody, handle);

			// Disable collisions
			if (!desc.enableCollision && connectedBody.IsValid())
				collisionFilter.DisableJointCollisions(handle, OwnerHandle(body), OwnerHandle(connectedBody));

			NotifyActivated(handle);
			return handle;
		}

		JointHandle Add(const BallJointDescription& desc, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			JointSet& activeSet = GetActiveSet();
			JointHandle handle = JointHandle(idPool.Get());

			RigidbodyHandle body = desc.GetBody();
			RigidbodyHandle connectedBody = desc.GetConnectedBody();
			QT_ASSERT(body.IsValid(), "A joint needs a valid body");

			// Frames are given relative to the body's origin; a world side's frame is in world space.
			const Math::Pose anchor = rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetInternalLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor();

			BallJoint joint = { body, anchor, connectedBody, connectedAnchor, desc.GetCompliance(),
				desc.swingShape, desc.swingYMin, desc.swingYMax, desc.swingZMin, desc.swingZMax, desc.twistMin, desc.twistMax, desc.damping, desc.freeDamping };
			joint.breakLimits = { desc.breakForce, desc.breakTorque };

			int indexInTypeSet = activeSet.GetTypeSet<BallJoint>().Add(joint, handle);
			SaveHandleToMemoryLocationMapping(handle, JointMemoryLocation(0, (int)JointType::BallJoint, indexInTypeSet));

			rigidbodies.AddAttachedJoint(body, handle);
			if (connectedBody.IsValid())
				rigidbodies.AddAttachedJoint(connectedBody, handle);

			// Disable collisions
			if (!desc.enableCollision && connectedBody.IsValid())
				collisionFilter.DisableJointCollisions(handle, OwnerHandle(body), OwnerHandle(connectedBody));

			NotifyActivated(handle);
			return handle;
		}

		JointHandle Add(const HingeJointDescription& desc, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			JointSet& activeSet = GetActiveSet();
			JointHandle handle = JointHandle(idPool.Get());

			RigidbodyHandle body = desc.GetBody();
			RigidbodyHandle connectedBody = desc.GetConnectedBody();
			QT_ASSERT(body.IsValid(), "A joint needs a valid body");

			// Frames are given relative to the body's origin; a world side's frame is in world space.
			const Math::Pose anchor = rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetInternalLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor();

			HingeJoint joint = { body, anchor, connectedBody, connectedAnchor, desc.GetCompliance(),
				desc.damping, desc.freeDamping, desc.minLimit, desc.maxLimit, desc.motor };
			joint.breakLimits = { desc.breakForce, desc.breakTorque };

			int indexInTypeSet = activeSet.GetTypeSet<HingeJoint>().Add(joint, handle);
			SaveHandleToMemoryLocationMapping(handle, JointMemoryLocation(0, (int)JointType::HingeJoint, indexInTypeSet));

			rigidbodies.AddAttachedJoint(body, handle);
			if (connectedBody.IsValid())
				rigidbodies.AddAttachedJoint(connectedBody, handle);

			if (!desc.enableCollision && connectedBody.IsValid())
				collisionFilter.DisableJointCollisions(handle, OwnerHandle(body), OwnerHandle(connectedBody));

			NotifyActivated(handle);
			return handle;
		}

		JointHandle Add(const SliderJointDescription& desc, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			JointSet& activeSet = GetActiveSet();
			JointHandle handle = JointHandle(idPool.Get());

			RigidbodyHandle body = desc.GetBody();
			RigidbodyHandle connectedBody = desc.GetConnectedBody();
			QT_ASSERT(body.IsValid(), "A joint needs a valid body");

			// Frames are given relative to the body's origin; a world side's frame is in world space.
			const Math::Pose anchor = rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetInternalLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor();

			SliderJoint joint = { body, anchor, connectedBody, connectedAnchor, desc.GetCompliance(),
				desc.damping, desc.freeDamping, desc.minLimit, desc.maxLimit, desc.motor };
			joint.breakLimits = { desc.breakForce, desc.breakTorque };

			int indexInTypeSet = activeSet.GetTypeSet<SliderJoint>().Add(joint, handle);
			SaveHandleToMemoryLocationMapping(handle, JointMemoryLocation(0, (int)JointType::SliderJoint, indexInTypeSet));

			rigidbodies.AddAttachedJoint(body, handle);
			if (connectedBody.IsValid())
				rigidbodies.AddAttachedJoint(connectedBody, handle);

			if (!desc.enableCollision && connectedBody.IsValid())
				collisionFilter.DisableJointCollisions(handle, OwnerHandle(body), OwnerHandle(connectedBody));

			NotifyActivated(handle);
			return handle;
		}

		// Keeps the anchors on a body in place when its mass frame changes: they're stored in the mass frame,
		// so we re-express them from the old one to the new one.
		void UpdateRigidAnchors(const RigidbodyHandle body, const Math::Pose& oldLocalMassPose, const Math::Pose& newLocalMassPose, const std::vector<JointHandle>& attachedJoints)
		{
			// Remap vector anchor
			auto remapV = [&](Math::Vector3& anchor)
				{
					anchor = newLocalMassPose.WorldToLocal(oldLocalMassPose.LocalToWorld(anchor));
				};

			// Remap pose anchor
			auto remapP = [&](Math::Pose& anchor)
				{
					anchor = newLocalMassPose.WorldToLocal(oldLocalMassPose.LocalToWorld(anchor));
				};

			// A joint between a body and itself is in the list twice: remap it once.
			std::vector<JointHandle> done;

			for (const JointHandle handle : attachedJoints)
			{
				if (std::find(done.begin(), done.end(), handle) != done.end())
					continue;
				done.push_back(handle);
				MarkDirty(handle);

				const JointMemoryLocation& memLoc = handleToMemoryLocation[handle];
				JointSet& set = jointSets[memLoc.GetSetIndex()];

				switch (memLoc.GetJointType())
				{
				case (int)JointType::DistanceRigidRigid:
				{
					auto& joint = GetInternalJoint<DistanceJoint_RigidRigid>(handle);
					if (joint.bodyA == body) remapV(joint.localAnchorA);
					if (joint.bodyB == body) remapV(joint.localAnchorB);
					break;
				}
				case (int)JointType::DistanceParticleRigid:
				{
					auto& joint = GetInternalJoint<DistanceJoint_ParticleRigid>(handle);
					if (joint.body == body) remapV(joint.localAnchor);
					break;
				}
				case (int)JointType::FixedJoint:
				{
					auto& joint = GetInternalJoint<FixedJoint>(handle);
					if (joint.bodyA == body) remapP(joint.localAnchorA);
					if (joint.bodyB == body) remapP(joint.localAnchorB);
					break;
				}
				case (int)JointType::BallJoint:
				{
					auto& joint = GetInternalJoint<BallJoint>(handle);
					if (joint.bodyA == body) remapP(joint.localAnchorA);
					if (joint.bodyB == body) remapP(joint.localAnchorB);
					break;
				}
				case (int)JointType::HingeJoint:
				{
					auto& joint = GetInternalJoint<HingeJoint>(handle);
					if (joint.bodyA == body) remapP(joint.localAnchorA);
					if (joint.bodyB == body) remapP(joint.localAnchorB);
					break;
				}
				case (int)JointType::SliderJoint:
				{
					auto& joint = GetInternalJoint<SliderJoint>(handle);
					if (joint.bodyA == body) remapP(joint.localAnchorA);
					if (joint.bodyB == body) remapP(joint.localAnchorB);
					break;
				}
				default:
					break;
				}
			}
		}

		// Removes the joint. Also removes the joint from the lookup arrays on each affected body.
		void Remove(const JointHandle handle, SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			JointMemoryLocation memLoc = handleToMemoryLocation[handle];
			
			QT_ASSERT(memLoc.IsValid(), "Removing a joint that doesn't exist");

			NotifyDeactivating(handle);

			// Remove joint from lookup arrays on connected bodies.
			switch (memLoc.GetJointType())
			{
			case (int)JointType::DistanceRigidRigid:
			{
				auto& joint = GetInternalJoint<DistanceJoint_RigidRigid>(handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if (joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);
			}
				break;
			case (int)JointType::DistanceParticleRigid:
			{
				auto& joint = GetInternalJoint<DistanceJoint_ParticleRigid>(handle);
				softbodies.RemoveAttachedJoint(joint.softbody, handle);
				if (joint.body.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.body, handle);
			}
				break;
			case (int)JointType::DistanceParticleParticle:
			{
				auto& joint = GetInternalJoint<DistanceJoint_ParticleParticle>(handle);
				softbodies.RemoveAttachedJoint(joint.softbodyA, handle);
				softbodies.RemoveAttachedJoint(joint.softbodyB, handle);
			}
				break;
			case (int)JointType::FixedJoint:
			{
				auto& joint = GetInternalJoint<FixedJoint>(handle);

				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if(joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);
			}
			break;
			case (int)JointType::BallJoint:
			{
				auto& joint = GetInternalJoint<BallJoint>(handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if (joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);
			}
			break;
			case (int)JointType::HingeJoint:
			{
				auto& joint = GetInternalJoint<HingeJoint>(handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if (joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);
			}
			break;
			case (int)JointType::SliderJoint:
			{
				auto& joint = GetInternalJoint<SliderJoint>(handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if (joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);
			}
			break;
			}

			// Re-enable collisions, if they were disabled
			collisionFilter.EnableJointCollisions(handle);

			// Remove joint from collection
			JointSet& set = jointSets[memLoc.GetSetIndex()];
			JointHandle swappedJointHandle;
			if (set.RemoveAtSwapBack(memLoc.GetJointType(), memLoc.GetIndex(), swappedJointHandle))
			{
				// Fix the swapped body handle (index -> removed body index)
				if (swappedJointHandle.IsValid())
					handleToMemoryLocation[swappedJointHandle].SetIndex(memLoc.GetIndex());

				// Invalidate the removed body's memory location.
				handleToMemoryLocation[handle].Invalidate();
				idPool.Release(handle);
			}
		}

		JointBreakLimits& GetBreakLimits(const JointHandle handle)
		{
			switch (handleToMemoryLocation[handle].GetJointType())
			{
			case (int)JointType::DistanceParticleRigid:    return GetInternalJoint<DistanceJoint_ParticleRigid>(handle).breakLimits;
			case (int)JointType::DistanceParticleParticle: return GetInternalJoint<DistanceJoint_ParticleParticle>(handle).breakLimits;
			case (int)JointType::FixedJoint:               return GetInternalJoint<FixedJoint>(handle).breakLimits;
			case (int)JointType::BallJoint:                return GetInternalJoint<BallJoint>(handle).breakLimits;
			case (int)JointType::HingeJoint:               return GetInternalJoint<HingeJoint>(handle).breakLimits;
			case (int)JointType::SliderJoint:              return GetInternalJoint<SliderJoint>(handle).breakLimits;
			default:                                       return GetInternalJoint<DistanceJoint_RigidRigid>(handle).breakLimits;
			}
		}

		// The body at the first end of a joint: always a body (the second end may be the world).
		OwnerHandle GetFirstOwner(const JointHandle handle)
		{
			const JointMemoryLocation memLoc = handleToMemoryLocation[handle];

			switch (memLoc.GetJointType())
			{
			case (int)JointType::DistanceRigidRigid:       return OwnerHandle(GetInternalJoint<DistanceJoint_RigidRigid>(handle).bodyA);
			case (int)JointType::DistanceParticleRigid:    return OwnerHandle(GetInternalJoint<DistanceJoint_ParticleRigid>(handle).softbody);
			case (int)JointType::DistanceParticleParticle: return OwnerHandle(GetInternalJoint<DistanceJoint_ParticleParticle>(handle).softbodyA);
			case (int)JointType::FixedJoint:               return OwnerHandle(GetInternalJoint<FixedJoint>(handle).bodyA);
			case (int)JointType::BallJoint:                return OwnerHandle(GetInternalJoint<BallJoint>(handle).bodyA);
			case (int)JointType::HingeJoint:               return OwnerHandle(GetInternalJoint<HingeJoint>(handle).bodyA);
			case (int)JointType::SliderJoint:              return OwnerHandle(GetInternalJoint<SliderJoint>(handle).bodyA);
			default:                                       return OwnerHandle();
			}
		}

		// The body at the second end of a joint. A None owner when that end is the world.
		OwnerHandle GetSecondOwner(const JointHandle handle)
		{
			// Packing an invalid handle would corrupt the owner type bits.
			const auto rigidOwner = [](const RigidbodyHandle body) { return body.IsValid() ? OwnerHandle(body) : OwnerHandle(); };

			const JointMemoryLocation memLoc = handleToMemoryLocation[handle];

			switch (memLoc.GetJointType())
			{
			case (int)JointType::DistanceRigidRigid:       return rigidOwner(GetInternalJoint<DistanceJoint_RigidRigid>(handle).bodyB);
			case (int)JointType::DistanceParticleRigid:    return rigidOwner(GetInternalJoint<DistanceJoint_ParticleRigid>(handle).body);
			case (int)JointType::DistanceParticleParticle: return OwnerHandle(GetInternalJoint<DistanceJoint_ParticleParticle>(handle).softbodyB);
			case (int)JointType::FixedJoint:               return rigidOwner(GetInternalJoint<FixedJoint>(handle).bodyB);
			case (int)JointType::BallJoint:                return rigidOwner(GetInternalJoint<BallJoint>(handle).bodyB);
			case (int)JointType::HingeJoint:               return rigidOwner(GetInternalJoint<HingeJoint>(handle).bodyB);
			case (int)JointType::SliderJoint:              return rigidOwner(GetInternalJoint<SliderJoint>(handle).bodyB);
			default:                                       return OwnerHandle();
			}
		}

		void MoveToSet(const JointHandle handle, const int toSetIndex)
		{
			JointMemoryLocation& location = handleToMemoryLocation[handle];
			const int jointType = location.GetJointType();
			const int fromSetIndex = location.GetSetIndex();
			const int index = location.GetIndex();

			if (fromSetIndex == toSetIndex)
				return;

			QT_ASSERT(toSetIndex < (int)jointSets.size(), "Moving a joint to a set that doesn't exist");

			if (fromSetIndex == 0)
				NotifyDeactivating(handle);

			JointSet& from = jointSets[fromSetIndex];
			JointSet& to = jointSets[toSetIndex];

			const uint32_t newIndex = to.AddFrom(from, jointType, index);

			JointHandle swapped;
			from.RemoveAtSwapBack(jointType, index, swapped);

			if (swapped.IsValid())
				handleToMemoryLocation[swapped].SetIndex(index);

			location = JointMemoryLocation(toSetIndex, jointType, (int)newIndex);

			if (toSetIndex == 0)
				NotifyActivated(handle);
		}

		/// <summary>
		/// Gets the total number of joints.
		/// </summary>
		int Size() const
		{
			int res = 0;
			for (int i = 0; i < jointSets.size(); i++)
			{
				const JointSet& set = jointSets[i];
				res += set.Size();
			}

			return res;
		}

		// Calls f(JointHandle) for every joint.
		// Don't modify the joint collection inside the callback.
		template <typename F>
		void ForEach(F&& f) const
		{
			for (const JointSet& set : jointSets)
				set.ForEach(f);
		}

		/// <summary>
		/// Removes all joints from the collection.
		/// </summary>
		void Clear()
		{
			for (int i = 0; i < jointSets.size(); i++)
			{
				JointSet& set = jointSets[i];
				set.Clear();
			}

			jointSets.clear();
			jointSets.push_back(JointSet()); //TODO: Check later.

			idPool.Clear();
			ClearEvents();
			dirtyJoints.clear();
			isDirty.clear();
		}

		bool JointExists(const JointHandle joint) const
		{
			return handleToMemoryLocation.size() > joint && handleToMemoryLocation[joint].IsValid();
		}
	};

}
