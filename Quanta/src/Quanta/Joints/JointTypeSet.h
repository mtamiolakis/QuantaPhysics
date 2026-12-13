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

		uint32_t Size() const
		{
			return (uint32_t)indexToHandle.size();
		}

		uint32_t Add(const T& joint, JointHandle handle)
		{
			const int index = (int)joints.size();

			joints.push_back(joint);
			indexToHandle.push_back(handle);

			return index;
		}

		// Copies the body at 'sourceIndex' of another set to the end of this one, and returns its index here.
		uint32_t AddFrom(JointTypeSet<T>& source, const uint32_t sourceIndex)
		{
			const uint32_t index = Size();

			indexToHandle.push_back(source.indexToHandle[sourceIndex]);
			joints.push_back(source.joints[sourceIndex]);

			return index;
		}

		bool RemoveAtSwapBack(int index, JointHandle& swappedJoint)
		{
			if ((uint32_t)index >= Size())
			{
				return false;
			}

			const int lastIndex = Size() - 1;

			// Swap if not last
			if (index != lastIndex)
			{
				swappedJoint = indexToHandle[lastIndex];

				joints[index] = std::move(joints[lastIndex]);

				indexToHandle[index] = swappedJoint;
			}

			joints.pop_back();

			indexToHandle.pop_back();

			return true;
		}

		void Clear()
		{
			indexToHandle.clear();
			joints.clear();
		}
	};
}