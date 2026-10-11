#pragma once

#include <QUANTA_API.h>

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Joints/JointDescription.h>
#include <Quanta/Joints/JointMemoryLocation.h>
#include <Quanta/Joints/JointSet.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/LinkJointRef.h>
#include <Quanta/Joints/Joint.h>

namespace Quanta
{

	class QUANTA_API JointCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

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

		JointHandle Add(LinkJointDescription desc)
		{
			JointSet& activeSet = GetActiveSet();

			JointHandle handle = JointHandle(idPool.Get());

			switch (desc.GetJointType())
			{
			case LinkJointDescription::LinkJointType::RigidWorld:
				{
					LinkJoint_RigidWorld joint = {desc.GetRigidbody(), desc.GetAnchor(), desc.GetConnectedAnchor(), desc.length, desc.compliance};

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_RigidWorld>().Add(joint);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkRigidWorld, indexInTypeSet);

					handleToMemoryLocation.push_back(memLoc);
				}
				break;
			case LinkJointDescription::LinkJointType::RigidRigid:
				{
					LinkJoint_RigidRigid joint = { desc.GetRigidbody(), desc.GetAnchor(), desc.GetConnectedRigidbody(), desc.GetConnectedAnchor(), desc.length, desc.compliance };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_RigidRigid>().Add(joint);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkRigidRigid, indexInTypeSet);

					handleToMemoryLocation.push_back(memLoc);
				}
				break;
			case LinkJointDescription::LinkJointType::SoftRigid:
				{
					LinkJoint_RigidSoft joint = { desc.GetRigidbody(), desc.GetAnchor(), desc.GetConnectedSoftbody(), desc.GetConnectedParticleIndex(), desc.length, desc.compliance };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_RigidSoft>().Add(joint);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkSoftRigid, indexInTypeSet);

					handleToMemoryLocation.push_back(memLoc);
				}
				break;
			case LinkJointDescription::LinkJointType::SoftWorld:
				{
					LinkJoint_SoftWorld joint = {desc.GetSoftbody(), desc.GetParticleIndex(), desc.GetConnectedAnchor(), desc.length, desc.compliance};
				
					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_SoftWorld>().Add(joint);
					
					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkSoftWorld, indexInTypeSet);

					handleToMemoryLocation.push_back(memLoc);
				}
				break;
			case LinkJointDescription::LinkJointType::SoftSoft:
				{
					LinkJoint_SoftSoft joint = { desc.GetSoftbody(), desc.GetParticleIndex(), desc.GetConnectedSoftbody(), desc.GetConnectedParticleIndex(), desc.length, desc.compliance };

					int indexInTypeSet = activeSet.GetTypeSet<LinkJoint_SoftSoft>().Add(joint);

					JointMemoryLocation memLoc = JointMemoryLocation(0, (int)JointType::LinkSoftSoft, indexInTypeSet);

					handleToMemoryLocation.push_back(memLoc);
				}
				break;
			}

			return handle;
		}

		void Remove(const JointHandle joint)
		{
			// TODO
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
