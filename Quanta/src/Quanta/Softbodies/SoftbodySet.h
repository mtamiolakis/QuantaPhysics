#pragma once

#include <QUANTA_API.h>

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/Softbody.h>

namespace Quanta {

	struct QUANTA_API SoftbodySet
	{
	public:
		std::vector<SoftbodyHandle> indexToHandle;

		std::vector<Softbody> bodies;

		SoftbodySet(int expectedBodyCount);

		uint32_t Size() const;

		uint32_t Add(const SoftbodyDescription& desc, Quanta::Math::Pose pose, SoftbodyHandle handle);

		void Clear();
	};

}
