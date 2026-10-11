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

namespace Quanta
{

	class QUANTA_API JointCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

		void SaveHandleToMemoryLocationMapping(JointHandle& handle, JointMemoryLocation& memLoc)
		{
			const size_t index = (size_t)(int)handle;

			// Ensure size
			if (index >= handleToMemoryLocation.size())
			{
				handleToMemoryLocation.resize(index + 1, JointMemoryLocation());
			}

			handleToMemoryLocation[index] = memLoc;
		}

		template <typename T>
		void RemoveSwapBack(JointHandle handle, SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies)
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

				typeSet.joints[index] = typeSet.joints[lastIndex];
				typeSet.indexToHandle[index] = movedHandle;

				handleToMemoryLocation[movedHandle] = memLoc;
			}

			typeSet.joints.pop_back();
			typeSet.indexToHandle.pop_back();

			// Invalidate the removed joint's handle.
			handleToMemoryLocation[handle] = JointMemoryLocation();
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
					LinkJoint_RigidWorld joint = {desc.GetRigidbody(), desc.GetAnchor(), desc.GetConnectedAnchor(), desc.length, desc.compliance};

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_RigidWorld>().Add(joint, handle);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkRigidWorld, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);


					rigidbodies.AddAttachedJoint(desc.GetRigidbody(), handle);
				}
				break;
			case LinkJointDescription::LinkJointType::RigidRigid:
				{
					LinkJoint_RigidRigid joint = { desc.GetRigidbody(), desc.GetAnchor(), desc.GetConnectedRigidbody(), desc.GetConnectedAnchor(), desc.length, desc.compliance };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_RigidRigid>().Add(joint, handle);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkRigidRigid, indexInTypeSet);

					SaveHandleToMemoryLocationMapping(handle, memLoc);


					rigidbodies.AddAttachedJoint(desc.GetRigidbody(), handle);
					rigidbodies.AddAttachedJoint(desc.GetConnectedRigidbody(), handle);
				}
				break;
			case LinkJointDescription::LinkJointType::SoftRigid:
				{
					LinkJoint_SoftRigid joint = { desc.GetSoftbody(), desc.GetParticleIndex(), desc.GetConnectedRigidbody(), desc.GetConnectedAnchor(), desc.length, desc.compliance };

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

		// Removes the joint. Also removes the joint from the lookup arrays on each affected body.
		void Remove(const JointHandle handle, SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies)
		{
			JointMemoryLocation memLoc = handleToMemoryLocation[handle];
			
			assert(memLoc.IsValid());

			switch (memLoc.GetJointType())
			{
			case (int)JointType::LinkRigidWorld:
				RemoveSwapBack<LinkJoint_RigidWorld>(handle, softbodies, rigidbodies);
				break;
			case (int)JointType::LinkRigidRigid:
				RemoveSwapBack<LinkJoint_RigidRigid>(handle, softbodies, rigidbodies);
				break;
			case (int)JointType::LinkSoftRigid:
				RemoveSwapBack<LinkJoint_SoftRigid>(handle, softbodies, rigidbodies);
				break;
			case (int)JointType::LinkSoftWorld:
				RemoveSwapBack<LinkJoint_SoftWorld>(handle, softbodies, rigidbodies);
				break;
			case (int)JointType::LinkSoftSoft:
				RemoveSwapBack<LinkJoint_SoftSoft>(handle, softbodies, rigidbodies);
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
