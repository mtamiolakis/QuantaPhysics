#pragma once

#include <QUANTA_API.h>

#include <vector>
#include <cstdint>

namespace Quanta
{
	template <typename T>
	struct QUANTA_API JointTypeSet
	{
		std::vector<JointHandle> indexToHandle;
		std::vector<T> joints;

		uint32_t Add(const T& joint, JointHandle handle)
		{
			const int index = joints.size();

			joints.push_back(joint);
			indexToHandle.push_back(handle);

			return index;
		}
	};
}