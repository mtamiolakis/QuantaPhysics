#pragma once

#include <QUANTA_API.h>

#include <Quanta/Softbodies/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodySolverData.h>

namespace Quanta {

	struct QUANTA_API SoftbodySet
	{
	public:
		std::vector<SoftbodyHandle> indexToHandle;

		std::vector<Softbody> bodies;

		SoftbodySet(int expectedBodyCount);

		uint32_t Size();

		uint32_t Add(const SoftbodyDescription& desc, SoftbodyHandle handle)
		{
			uint32_t index = indexToHandle.size();

			bodies.push_back(Softbody(desc));
			indexToHandle.push_back(handle);

			return index;
		}
	};

}
