#pragma once

#include <QUANTA_API.h>

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Joints/JointDescription.h>
#include <Quanta/Joints/JointMemoryLocation.h>
#include <Quanta/Joints/JointSet.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/LinkJointRef.h>
#include <Quanta/Joints/Joint.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>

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

		// Adds the joint. Also adds the joint from the lookup arrays on each affected body.
		JointHandle Add(LinkJointDescription desc, SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies)
		{
			JointSet& activeSet = GetActiveSet();

			JointHandle handle = JointHandle(idPool.Get());

			switch (desc.GetJointType())
			{
			case LinkJointDescription::LinkJointType::RigidWorld:
				{
					// Anchor was expressed in the frame of the rigidbody origin. Convert it to mass frame.
					const Math::Vector3 anchor = rigidbodies.GetLocalMassPose(desc.GetRigidbody()).WorldToLocal(desc.GetAnchor());

					LinkJoint_RigidWorld joint = {desc.GetRigidbody(), anchor, desc.GetConnectedAnchor(), desc.length, desc.compliance};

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

					LinkJoint_RigidRigid joint = { desc.GetRigidbody(), anchorA, desc.GetConnectedRigidbody(), anchorB, desc.length, desc.compliance };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_RigidRigid>().Add(joint, handle);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkRigidRigid, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);


					rigidbodies.AddAttachedJoint(desc.GetRigidbody(), handle);
					rigidbodies.AddAttachedJoint(desc.GetConnectedRigidbody(), handle);
				}
				break;
			case LinkJointDescription::LinkJointType::SoftRigid:
				{
					// Anchor was expressed in the frame of the rigidbody origin. Convert it to mass frame.
					const Math::Vector3 anchor = rigidbodies.GetLocalMassPose(desc.GetConnectedRigidbody()).WorldToLocal(desc.GetConnectedAnchor());

					LinkJoint_SoftRigid joint = { desc.GetSoftbody(), desc.GetParticleIndex(), desc.GetConnectedRigidbody(), anchor, desc.length, desc.compliance };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_SoftRigid>().Add(joint, handle);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkSoftRigid, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);


					softbodies.AddAttachedJoint(desc.GetSoftbody(), handle);
					rigidbodies.AddAttachedJoint(desc.GetConnectedRigidbody(), handle);
				}
				break;
			case LinkJointDescription::LinkJointType::SoftWorld:
				{
					LinkJoint_SoftWorld joint = {desc.GetSoftbody(), desc.GetParticleIndex(), desc.GetConnectedAnchor(), desc.length, desc.compliance};
				
					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_SoftWorld>().Add(joint, handle);
					
					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkSoftWorld, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);


					softbodies.AddAttachedJoint(desc.GetSoftbody(), handle);
				}
				break;
			case LinkJointDescription::LinkJointType::SoftSoft:
				{
					LinkJoint_SoftSoft joint = { desc.GetSoftbody(), desc.GetParticleIndex(), desc.GetConnectedSoftbody(), desc.GetConnectedParticleIndex(), desc.length, desc.compliance };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_SoftSoft>().Add(joint, handle);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkSoftSoft, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);
				
			
					softbodies.AddAttachedJoint(desc.GetSoftbody(), handle);
					softbodies.AddAttachedJoint(desc.GetConnectedSoftbody(), handle);
				}
				break;
			}

			return handle;
		}

		// Keeps the anchors on a body in place when its mass frame changes: they're stored in the mass frame,
		// so we re-express them from the old one to the new one.
		void UpdateRigidAnchors(const RigidbodyHandle body, const Math::Pose& oldLocalMassPose, const Math::Pose& newLocalMassPose, const std::vector<JointHandle>& attachedJoints)
		{
			auto remap = [&](Math::Vector3& anchor)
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
					LinkJoint_RigidWorld& joint = set.GetTypeSet<LinkJoint_RigidWorld>().joints[memLoc.GetIndex()];
					remap(joint.anchor);
					break;
				}
				case (int)JointType::LinkRigidRigid:
				{
					LinkJoint_RigidRigid& joint = set.GetTypeSet<LinkJoint_RigidRigid>().joints[memLoc.GetIndex()];
					if (joint.bodyA == body) remap(joint.localAnchorA);
					if (joint.bodyB == body) remap(joint.localAnchorB);
					break;
				}
				case (int)JointType::LinkSoftRigid:
				{
					LinkJoint_SoftRigid& joint = set.GetTypeSet<LinkJoint_SoftRigid>().joints[memLoc.GetIndex()];
					remap(joint.localAnchorRb);
					break;
				}
				default:
					break;
				}
			}
		}

		// Removes the joint. Also removes the joint from the lookup arrays on each affected body.
		void Remove(const JointHandle handle, SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies)
		{
			JointMemoryLocation memLoc = handleToMemoryLocation[handle];
			
			assert(memLoc.IsValid());

			switch (memLoc.GetJointType())
			{
			case (int)JointType::LinkRigidWorld:
			{
				LinkJoint_RigidWorld& joint = jointSets[memLoc.GetSetIndex()].GetTypeSet<LinkJoint_RigidWorld>().joints[memLoc.GetIndex()];
				rigidbodies.RemoveAttachedJoint(joint.body, handle);

				RemoveSwapBack<LinkJoint_RigidWorld>(handle);
			}
				break;
			case (int)JointType::LinkRigidRigid:
			{
				LinkJoint_RigidRigid& joint = jointSets[memLoc.GetSetIndex()].GetTypeSet<LinkJoint_RigidRigid>().joints[memLoc.GetIndex()];
				rigidbodies.RemoveAttachedJoint(joint.bodyA, handle);
				rigidbodies.RemoveAttachedJoint(joint.bodyB, handle);

				RemoveSwapBack<LinkJoint_RigidRigid>(handle);
			}
				break;
			case (int)JointType::LinkSoftRigid:
			{
				LinkJoint_SoftRigid& joint = jointSets[memLoc.GetSetIndex()].GetTypeSet<LinkJoint_SoftRigid>().joints[memLoc.GetIndex()];
				softbodies.RemoveAttachedJoint(joint.sb, handle);
				rigidbodies.RemoveAttachedJoint(joint.rb, handle);

				RemoveSwapBack<LinkJoint_SoftRigid>(handle);
			}
				break;
			case (int)JointType::LinkSoftWorld:
			{
				LinkJoint_SoftWorld& joint = jointSets[memLoc.GetSetIndex()].GetTypeSet<LinkJoint_SoftWorld>().joints[memLoc.GetIndex()];
				softbodies.RemoveAttachedJoint(joint.body, handle);

				RemoveSwapBack<LinkJoint_SoftWorld>(handle);
			}
				break;
			case (int)JointType::LinkSoftSoft:
			{
				LinkJoint_SoftSoft& joint = jointSets[memLoc.GetSetIndex()].GetTypeSet<LinkJoint_SoftSoft>().joints[memLoc.GetIndex()];
				softbodies.RemoveAttachedJoint(joint.bodyA, handle);
				softbodies.RemoveAttachedJoint(joint.bodyB, handle);

				RemoveSwapBack<LinkJoint_SoftSoft>(handle);
			}
				break;
			}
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

		LinkJointReference GetLinkJointReference(const JointHandle handle)
		{
			return LinkJointReference(handle, *this);
		}

		bool JointExists(const JointHandle joint) const
		{
			return handleToMemoryLocation.size() > joint && handleToMemoryLocation[joint].IsValid();
		}
	};

}
