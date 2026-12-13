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

		template <typename T>
		const JointTypeSet<T>& GetTypeSet() const
		{
			return std::get<JointTypeSet<T>>(typeSets);
		}

		/// <summary>
		/// Gets the total number of joints in this set.
		/// </summary>
		/// <returns>The number of joints.</returns>
		int Size() const
		{
			int size = 0;
			std::apply([&](auto&... sets) { ((size += (int)sets.Size()), ...); }, typeSets);
			return size;
		}

		template <typename T>
		uint32_t AddFrom(JointTypeSet<T>& source, const int sourceIndex)
		{
			JointTypeSet<T>& typeSet = GetTypeSet<T>();

			return typeSet.AddFrom(source, sourceIndex);
		}

		// Copies the joint at 'sourceIndex' of another set to the end of this one, and returns its index here.
		uint32_t AddFrom(JointSet& source, const int typeIndex, const int sourceIndex)
		{
			switch (typeIndex)
			{
			case (int)JointType::DistanceRigidRigid:
				return AddFrom(source.GetTypeSet<DistanceJoint_RigidRigid>(), sourceIndex);
			case (int)JointType::DistanceParticleRigid:
				return AddFrom(source.GetTypeSet<DistanceJoint_ParticleRigid>(), sourceIndex);
			case (int)JointType::DistanceParticleParticle:
				return AddFrom(source.GetTypeSet<DistanceJoint_ParticleParticle>(), sourceIndex);
			case (int)JointType::FixedJoint:
				return AddFrom(source.GetTypeSet<FixedJoint>(), sourceIndex);
			case (int)JointType::BallJoint:
				return AddFrom(source.GetTypeSet<BallJoint>(), sourceIndex);
			case (int)JointType::HingeJoint:
				return AddFrom(source.GetTypeSet<HingeJoint>(), sourceIndex);
			case (int)JointType::SliderJoint:
				return AddFrom(source.GetTypeSet<SliderJoint>(), sourceIndex);
			}

			QT_ASSERT(false, "Unknown joint type");
			return 0u;
		}

		template <typename T>
		bool RemoveAtSwapBack(int index, JointHandle& swappedJoint)
		{
			JointTypeSet<T>& typeSet = GetTypeSet<T>();

			return typeSet.RemoveAtSwapBack(index, swappedJoint);
		}

		bool RemoveAtSwapBack(int typeIndex, int index, JointHandle& swappedJoint)
		{
			switch (typeIndex)
			{
			case (int)JointType::DistanceRigidRigid:
				return RemoveAtSwapBack<DistanceJoint_RigidRigid>(index, swappedJoint);
			case (int)JointType::DistanceParticleRigid:
				return RemoveAtSwapBack<DistanceJoint_ParticleRigid>(index, swappedJoint);
			case (int)JointType::DistanceParticleParticle:
				return RemoveAtSwapBack<DistanceJoint_ParticleParticle>(index, swappedJoint);
			case (int)JointType::FixedJoint:
				return RemoveAtSwapBack<FixedJoint>(index, swappedJoint);
			case (int)JointType::BallJoint:
				return RemoveAtSwapBack<BallJoint>(index, swappedJoint);
			case (int)JointType::HingeJoint:
				return RemoveAtSwapBack<HingeJoint>(index, swappedJoint);
			case (int)JointType::SliderJoint:
				return RemoveAtSwapBack<SliderJoint>(index, swappedJoint);
			}

			QT_ASSERT(false, "Unknown joint type");
			return false;
		}

		// Calls f(JointHandle) for every joint in the set.
		// Don't modify the joint set inside the callback.
		template <typename F>
		void ForEach(F&& f) const
		{
			std::apply([&](const auto&... sets)
				{
					(([&]
						{
							for (const JointHandle handle : sets.indexToHandle)
								f(handle);
						}()), ...);
				}, typeSets);
		}

		void Clear()
		{
			std::apply([](auto&... sets) { ((sets.Clear()), ...); }, typeSets);
		}
	};

}
