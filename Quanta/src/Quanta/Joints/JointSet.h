#pragma once

#include <QUANTA_API.h>

#include <tuple>

#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/Joint.h>
#include <Quanta/Joints/JointTypeSet.h>

namespace Quanta
{

	struct QUANTA_API JointSet
	{
	public:
		std::tuple<
			JointTypeSet<DistanceJoint_RigidRigid>,
			JointTypeSet<DistanceJoint_ParticleRigid>,
			JointTypeSet<DistanceJoint_ParticleParticle>,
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
			int size = 0;
			std::apply([&](auto&... sets) { ((size += (int)sets.joints.size()), ...); }, typeSets);
			return size;
		}

		void Clear()
		{
			std::apply([](auto&... sets) { ((sets.joints.clear(), sets.indexToHandle.clear()), ...); }, typeSets);
		}
	};

}
