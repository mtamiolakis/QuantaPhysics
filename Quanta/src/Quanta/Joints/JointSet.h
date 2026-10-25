#pragma once

#include <QUANTA_API.h>

#include <tuple>

#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/Joint.h>
#include <Quanta/Joints/JointTypeSet.h>
#include <Quanta/Joints/JointDescription.h>

namespace Quanta
{

	struct QUANTA_API JointSet
	{
	public:
		std::tuple<
			JointTypeSet<LinkJoint_SoftWorld>,
			JointTypeSet<LinkJoint_SoftSoft>,
			JointTypeSet<LinkJoint_RigidWorld>,
			JointTypeSet<LinkJoint_RigidRigid>,
			JointTypeSet<LinkJoint_SoftRigid>,
			JointTypeSet<FixedJoint>,
			JointTypeSet<BallJoint>,
			JointTypeSet<HingeJoint>,
			JointTypeSet<SliderJoint>
		> typeSets;

		
		template <typename T>
		JointTypeSet<T>& GetTypeSet()
		{
			return std::get<JointTypeSet<T>>(typeSets);
		}

		/// <summary>
		/// Gets the total number of constraints in this set.
		/// </summary>
		/// <returns>The number of constraints.</returns>
		int Size()
		{
			return
				GetTypeSet<LinkJoint_SoftWorld>().joints.size() +
				GetTypeSet<LinkJoint_SoftSoft>().joints.size() +
				GetTypeSet<LinkJoint_RigidWorld>().joints.size() +
				GetTypeSet<LinkJoint_RigidRigid>().joints.size() +
				GetTypeSet<LinkJoint_SoftRigid>().joints.size() + 
				GetTypeSet<FixedJoint>().joints.size() + 
				GetTypeSet<BallJoint>().joints.size() +
				GetTypeSet<HingeJoint>().joints.size()
				;
		}

		void Clear()
		{
			GetTypeSet<LinkJoint_SoftWorld>().joints.clear();
			GetTypeSet<LinkJoint_SoftSoft>().joints.clear();
			GetTypeSet<LinkJoint_RigidWorld>().joints.clear();
			GetTypeSet<LinkJoint_RigidRigid>().joints.clear();
			GetTypeSet<LinkJoint_SoftRigid>().joints.clear();
			GetTypeSet<FixedJoint>().joints.clear();
			GetTypeSet<BallJoint> ().joints.clear();
			GetTypeSet<HingeJoint>().joints.clear();
		}
	};

}
