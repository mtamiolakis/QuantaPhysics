#pragma once

#include <QUANTA_API.h>

#include <vector>
#include <cstdint>

namespace Quanta
{
	template <typename T>
	struct QUANTA_API JointTypeSet
	{
		std::vector<T> joints;

		uint32_t Add(T joint)
		{
			int index = joints.size();

			joints.push_back(joint);

			return index;
		}
	};
}