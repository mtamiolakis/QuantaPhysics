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
			JointTypeSet<LinkJoint_SoftSoft>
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
				GetTypeSet<LinkJoint_SoftSoft>().joints.size();
		}

		void Clear()
		{
			GetTypeSet<LinkJoint_SoftWorld>().joints.clear();
			GetTypeSet<LinkJoint_SoftSoft>().joints.clear();
		}
	};

}
