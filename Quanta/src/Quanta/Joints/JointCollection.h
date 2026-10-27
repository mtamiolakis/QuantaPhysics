#pragma once

#include <QUANTA_API.h>

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Joints/JointMemoryLocation.h>
#include <Quanta/Joints/JointSet.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/Joint.h>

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

#include <cassert>
#include <algorithm>

namespace Quanta
{

	class QUANTA_API JointCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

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

		template <typename T>
		void RemoveSwapBack(JointHandle handle)
		{
			assert(handleToMemoryLocation[handle].IsValid());

			JointMemoryLocation memLoc = handleToMemoryLocation[handle];

			JointTypeSet<T>& typeSet = jointSets[memLoc.GetSetIndex()].GetTypeSet<T>();

			// If this is the last joint, simply remove
			// otherwise we swap the last with this and then remove.
			
			const int index = memLoc.GetIndex();
			const int lastIndex = (int)typeSet.joints.size() - 1;

			// If not the last one, we swap the last element to the removed element pos.
			if (index != lastIndex)
			{
				const JointHandle movedHandle = typeSet.indexToHandle[lastIndex];

				typeSet.joints[index] = std::move(typeSet.joints[lastIndex]);
				typeSet.indexToHandle[index] = movedHandle;

				handleToMemoryLocation[movedHandle] = memLoc;
			}

			typeSet.joints.pop_back();
			typeSet.indexToHandle.pop_back();

			// Invalidate the removed joint's handle.
			handleToMemoryLocation[handle].Invalidate();
			idPool.Release(handle);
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

		JointSet& GetActiveSet()
		{
			return jointSets[0];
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

			const DistanceJointEnd& a = desc.GetEndA();
			const DistanceJointEnd& b = desc.GetEndB();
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
				assert(a.kind == Kind::Rigidbody);
				const RigidbodyHandle bodyB = rigidOf(b);
				DistanceJoint_RigidRigid joint = { a.rigidbody, anchorOf(a), bodyB, anchorOf(b), settings };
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

			assert(body.IsValid()); // Body should always be valid.

			const Math::Pose anchor = rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetInternalLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor(); // If connected body exists, convert otherwise the anchor is given in world space.

			FixedJoint joint = { body, anchor, connectedBody, connectedAnchor, desc.GetCompliance(), desc.GetLinearDamping(), desc.GetAngularDamping()};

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

			return handle;
		}

		JointHandle Add(const BallJointDescription& desc, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			JointSet& activeSet = GetActiveSet();
			JointHandle handle = JointHandle(idPool.Get());

			RigidbodyHandle body = desc.GetBody();
			RigidbodyHandle connectedBody = desc.GetConnectedBody();
			assert(body.IsValid());

			// Frames are given relative to the body's origin; a world side's frame is in world space.
			const Math::Pose anchor = rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetInternalLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor();

			BallJoint joint = { body, anchor, connectedBody, connectedAnchor, desc.GetCompliance(),
				desc.swingShape, desc.swingYMin, desc.swingYMax, desc.swingZMin, desc.swingZMax, desc.twistMin, desc.twistMax };

			int indexInTypeSet = activeSet.GetTypeSet<BallJoint>().Add(joint, handle);
			SaveHandleToMemoryLocationMapping(handle, JointMemoryLocation(0, (int)JointType::BallJoint, indexInTypeSet));

			rigidbodies.AddAttachedJoint(body, handle);
			if (connectedBody.IsValid())
				rigidbodies.AddAttachedJoint(connectedBody, handle);

			// Disable collisions
			if (!desc.enableCollision && connectedBody.IsValid())
				collisionFilter.DisableJointCollisions(handle, OwnerHandle(body), OwnerHandle(connectedBody));

			return handle;
		}

		JointHandle Add(const HingeJointDescription& desc, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			JointSet& activeSet = GetActiveSet();
			JointHandle handle = JointHandle(idPool.Get());

			RigidbodyHandle body = desc.GetBody();
			RigidbodyHandle connectedBody = desc.GetConnectedBody();
			assert(body.IsValid());

			// Frames are given relative to the body's origin; a world side's frame is in world space.
			const Math::Pose anchor = rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetInternalLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor();

			HingeJoint joint = { body, anchor, connectedBody, connectedAnchor, desc.GetCompliance(),
				desc.linearDamping, desc.angularDamping, desc.minLimit, desc.maxLimit, desc.motor };

			int indexInTypeSet = activeSet.GetTypeSet<HingeJoint>().Add(joint, handle);
			SaveHandleToMemoryLocationMapping(handle, JointMemoryLocation(0, (int)JointType::HingeJoint, indexInTypeSet));

			rigidbodies.AddAttachedJoint(body, handle);
			if (connectedBody.IsValid())
				rigidbodies.AddAttachedJoint(connectedBody, handle);

			if (!desc.enableCollision && connectedBody.IsValid())
				collisionFilter.DisableJointCollisions(handle, OwnerHandle(body), OwnerHandle(connectedBody));

			return handle;
		}

		JointHandle Add(const SliderJointDescription& desc, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			JointSet& activeSet = GetActiveSet();
			JointHandle handle = JointHandle(idPool.Get());

			RigidbodyHandle body = desc.GetBody();
			RigidbodyHandle connectedBody = desc.GetConnectedBody();
			assert(body.IsValid());

			// Frames are given relative to the body's origin; a world side's frame is in world space.
			const Math::Pose anchor = rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetInternalLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor();

			SliderJoint joint = { body, anchor, connectedBody, connectedAnchor, desc.GetCompliance(),
				desc.linearDamping, desc.angularDamping, desc.minLimit, desc.maxLimit, desc.motor };

			int indexInTypeSet = activeSet.GetTypeSet<SliderJoint>().Add(joint, handle);
			SaveHandleToMemoryLocationMapping(handle, JointMemoryLocation(0, (int)JointType::SliderJoint, indexInTypeSet));

			rigidbodies.AddAttachedJoint(body, handle);
			if (connectedBody.IsValid())
				rigidbodies.AddAttachedJoint(connectedBody, handle);

			if (!desc.enableCollision && connectedBody.IsValid())
				collisionFilter.DisableJointCollisions(handle, OwnerHandle(body), OwnerHandle(connectedBody));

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
			
			assert(memLoc.IsValid());

			switch (memLoc.GetJointType())
			{
			case (int)JointType::DistanceRigidRigid:
			{
				auto& joint = GetInternalJoint<DistanceJoint_RigidRigid>(handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if (joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);

				RemoveSwapBack<DistanceJoint_RigidRigid>(handle);
			}
				break;
			case (int)JointType::DistanceParticleRigid:
			{
				auto& joint = GetInternalJoint<DistanceJoint_ParticleRigid>(handle);
				softbodies.RemoveAttachedJoint(joint.softbody, handle);
				if (joint.body.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.body, handle);

				RemoveSwapBack<DistanceJoint_ParticleRigid>(handle);
			}
				break;
			case (int)JointType::DistanceParticleParticle:
			{
				auto& joint = GetInternalJoint<DistanceJoint_ParticleParticle>(handle);
				softbodies.RemoveAttachedJoint(joint.softbodyA, handle);
				softbodies.RemoveAttachedJoint(joint.softbodyB, handle);

				RemoveSwapBack<DistanceJoint_ParticleParticle>(handle);
			}
				break;
			case (int)JointType::FixedJoint:
			{
				auto& joint = GetInternalJoint<FixedJoint>(handle);

				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if(joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);

				RemoveSwapBack<FixedJoint>(handle);
			}
			break;
			case (int)JointType::BallJoint:
			{
				auto& joint = GetInternalJoint<BallJoint>(handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if (joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);
				RemoveSwapBack<BallJoint>(handle);
			}
			break;
			case (int)JointType::HingeJoint:
			{
				auto& joint = GetInternalJoint<HingeJoint>(handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if (joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);
				RemoveSwapBack<HingeJoint>(handle);
			}
			break;
			case (int)JointType::SliderJoint:
			{
				auto& joint = GetInternalJoint<SliderJoint>(handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				if (joint.bodyB.IsValid())
					rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);
				RemoveSwapBack<HingeJoint>(handle);
			}
			break;
			}

			// Re-enable collisions, if they were disabled
			collisionFilter.EnableJointCollisions(handle);
		}

		/// <summary>
		/// Gets the total number of constraints.
		/// </summary>
		void Size()
		{
			int res = 0;
			for (int i = 0; i < jointSets.size(); i++)
			{
				JointSet& set = jointSets[i];
				res += set.Size();
			}
		}

		/// <summary>
		/// Removes all constraints from the collection.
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
		}

		bool JointExists(const JointHandle joint) const
		{
			return handleToMemoryLocation.size() > joint && handleToMemoryLocation[joint].IsValid();
		}
	};

}
