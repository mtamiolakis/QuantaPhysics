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
#include <Quanta/Joints/Descriptions/LinkJointDescription.h>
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

		// Adds the joint. Also adds the joint from the lookup arrays on each affected body.
		JointHandle Add(const LinkJointDescription& desc, SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, CollisionFilter& collisionFilter)
		{
			JointSet& activeSet = GetActiveSet();

			JointHandle handle = JointHandle(idPool.Get());

			switch (desc.GetJointType())
			{
			case LinkJointDescription::LinkJointType::RigidWorld:
				{
					// Anchor was expressed in the frame of the rigidbody origin. Convert it to mass frame.
					const Math::Vector3 anchor = rigidbodies.GetLocalMassPose(desc.GetRigidbody()).WorldToLocal(desc.GetAnchor());

					LinkJoint_RigidWorld joint = {desc.GetRigidbody(), anchor, desc.GetConnectedAnchor(), desc.length, desc.compliance, desc.damping};

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_RigidWorld>().Add(joint, handle);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkRigidWorld, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);

					rigidbodies.AddAttachedJoint(desc.GetRigidbody(), handle);
					
				}
				break;
			case LinkJointDescription::LinkJointType::RigidRigid:
				{
					// Anchor are expressed in the frame of the rigidbody origin. Convert them to mass frame.
					const Math::Vector3 anchorA = rigidbodies.GetLocalMassPose(desc.GetRigidbody()).WorldToLocal(desc.GetAnchor());
					const Math::Vector3 anchorB = rigidbodies.GetLocalMassPose(desc.GetConnectedRigidbody()).WorldToLocal(desc.GetConnectedAnchor());

					LinkJoint_RigidRigid joint = { desc.GetRigidbody(), anchorA, desc.GetConnectedRigidbody(), anchorB, desc.length, desc.compliance, desc.damping };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_RigidRigid>().Add(joint, handle);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkRigidRigid, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);


					rigidbodies.AddAttachedJoint(desc.GetRigidbody(), handle);
					rigidbodies.AddAttachedJoint(desc.GetConnectedRigidbody(), handle);

					// Disable collisions
					if (!desc.enableCollision)
						collisionFilter.DisableJointCollisions(handle, OwnerHandle(desc.GetRigidbody()), OwnerHandle(desc.GetConnectedRigidbody()));
				}
				break;
			case LinkJointDescription::LinkJointType::SoftRigid:
				{
					// Anchor was expressed in the frame of the rigidbody origin. Convert it to mass frame.
					const Math::Vector3 anchor = rigidbodies.GetLocalMassPose(desc.GetConnectedRigidbody()).WorldToLocal(desc.GetConnectedAnchor());

					LinkJoint_SoftRigid joint = { desc.GetSoftbody(), desc.GetParticleIndex(), desc.GetConnectedRigidbody(), anchor, desc.length, desc.compliance, desc.damping };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_SoftRigid>().Add(joint, handle);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkSoftRigid, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);


					softbodies.AddAttachedJoint(desc.GetSoftbody(), handle);
					rigidbodies.AddAttachedJoint(desc.GetConnectedRigidbody(), handle);

					// Disable collisions
					if (!desc.enableCollision)
						collisionFilter.DisableJointCollisions(handle, OwnerHandle(desc.GetSoftbody()), OwnerHandle(desc.GetConnectedRigidbody()));
				}
				break;
			case LinkJointDescription::LinkJointType::SoftWorld:
				{
					LinkJoint_SoftWorld joint = {desc.GetSoftbody(), desc.GetParticleIndex(), desc.GetConnectedAnchor(), desc.length, desc.compliance, desc.damping };
				
					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_SoftWorld>().Add(joint, handle);
					
					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkSoftWorld, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);


					softbodies.AddAttachedJoint(desc.GetSoftbody(), handle);
				}
				break;
			case LinkJointDescription::LinkJointType::SoftSoft:
				{
					LinkJoint_SoftSoft joint = { desc.GetSoftbody(), desc.GetParticleIndex(), desc.GetConnectedSoftbody(), desc.GetConnectedParticleIndex(), desc.length, desc.compliance, desc.damping };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_SoftSoft>().Add(joint, handle);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkSoftSoft, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);
				
			
					softbodies.AddAttachedJoint(desc.GetSoftbody(), handle);
					softbodies.AddAttachedJoint(desc.GetConnectedSoftbody(), handle);

					// Disable collisions
					if (!desc.enableCollision)
						collisionFilter.DisableJointCollisions(handle, OwnerHandle(desc.GetSoftbody()), OwnerHandle(desc.GetConnectedSoftbody()));
				}
				break;
			}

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

			const Math::Pose anchor = rigidbodies.GetLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor(); // If connected body exists, convert otherwise the anchor is given in world space.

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
			const Math::Pose anchor = rigidbodies.GetLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor();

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
			const Math::Pose anchor = rigidbodies.GetLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor();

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
			const Math::Pose anchor = rigidbodies.GetLocalMassPose(body).WorldToLocal(desc.GetAnchor());
			const Math::Pose connectedAnchor = connectedBody.IsValid() ? rigidbodies.GetLocalMassPose(connectedBody).WorldToLocal(desc.GetConnectedAnchor()) : desc.GetConnectedAnchor();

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
				case (int)JointType::LinkRigidWorld:
				{
					auto& joint = GetInternalJoint<LinkJoint_RigidWorld>(handle);
					remapV(joint.anchor);
					break;
				}
				case (int)JointType::LinkRigidRigid:
				{
					auto& joint = GetInternalJoint<LinkJoint_RigidRigid>(handle);
					if (joint.bodyA == body) remapV(joint.localAnchorA);
					if (joint.bodyB == body) remapV(joint.localAnchorB);
					break;
				}
				case (int)JointType::LinkSoftRigid:
				{
					auto& joint = GetInternalJoint<LinkJoint_SoftRigid>(handle);
					remapV(joint.localAnchorRb);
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
			case (int)JointType::LinkRigidWorld:
			{
				auto& joint = GetInternalJoint<LinkJoint_RigidWorld>(handle);
				rigidbodies.RemoveAttachedJoint(joint.body, handle);

				RemoveSwapBack<LinkJoint_RigidWorld>(handle);
			}
				break;
			case (int)JointType::LinkRigidRigid:
			{
				auto& joint = GetInternalJoint<LinkJoint_RigidRigid>(handle);

				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);

				RemoveSwapBack<LinkJoint_RigidRigid>(handle);
			}
				break;
			case (int)JointType::LinkSoftRigid:
			{
				auto& joint = GetInternalJoint<LinkJoint_SoftRigid>(handle);

				softbodies.RemoveAttachedJoint(joint.sb, handle);
				rigidbodies.RemoveAttachedJoint(joint.rb, handle);

				RemoveSwapBack<LinkJoint_SoftRigid>(handle);
			}
				break;
			case (int)JointType::LinkSoftWorld:
			{
				auto& joint = GetInternalJoint<LinkJoint_SoftWorld>(handle);
				softbodies.RemoveAttachedJoint(joint.body, handle);

				RemoveSwapBack<LinkJoint_SoftWorld>(handle);
			}
				break;
			case (int)JointType::LinkSoftSoft:
			{
				auto& joint = GetInternalJoint<LinkJoint_SoftSoft>(handle);
				softbodies.RemoveAttachedJoint(joint.bodyA, handle);
				softbodies.RemoveAttachedJoint(joint.bodyB, handle);

				RemoveSwapBack<LinkJoint_SoftSoft>(handle);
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
