#pragma once

#include <QUANTA_API.h>

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodySolverData.h>

namespace Quanta {

	struct QUANTA_API SoftbodySet
	{
	public:
		std::vector<SoftbodyHandle> indexToHandle;

		std::vector<Softbody> bodies;

		SoftbodySet(int expectedBodyCount);

		uint32_t Size();

		uint32_t Add(const SoftbodyDescription& desc, Quanta::Math::Pose pose, SoftbodyHandle handle)
		{
			uint32_t index = indexToHandle.size();

			bodies.push_back(Softbody(desc, pose));
			indexToHandle.push_back(handle);

			return index;
		}

		void Clear()
		{
			bodies.clear();
			indexToHandle.clear();
		}
	};

}
