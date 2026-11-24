#pragma once

#include <vector>

#include <Quanta/Handles/ContactConstraintHandle.h>

namespace Quanta
{
	template <typename T>
	struct ContactConstraintTypeSet
	{
		std::vector<ContactConstraintHandle> indexToHandle;
		std::vector<T> constraints;

		uint32_t Size() const
		{
			return indexToHandle.size();
		}

		uint32_t Add(const T& joint, ContactConstraintHandle handle)
		{
			const int index = constraints.size();

			constraints.push_back(joint);
			indexToHandle.push_back(handle);

			return index;
		}

		// For an awake rigid contact: its values are in the solver's lanes.
		uint32_t AddHandle(ContactConstraintHandle handle)
		{
			const uint32_t index = Size();
			indexToHandle.push_back(handle);
			return index;
		}

		// Copies the body at 'sourceIndex' of another set to the end of this one, and returns its index here.
		uint32_t AddFrom(ContactConstraintTypeSet<T>& source, const uint32_t sourceIndex)
		{
			const uint32_t index = Size();

			indexToHandle.push_back(source.indexToHandle[sourceIndex]);
			constraints.push_back(source.constraints[sourceIndex]);

			return index;
		}

		bool RemoveAtSwapBack(int index, ContactConstraintHandle& swappedContact)
		{
			if (index >= Size())
			{
				return false;
			}

			const int lastIndex = Size() - 1;
			const bool hasValues = !constraints.empty();   // Awake rigid contacts have only handles

			// Swap if not last
			if (index != lastIndex)
			{
				swappedContact = indexToHandle[lastIndex];

				if (hasValues)
					constraints[index] = std::move(constraints[lastIndex]);

				indexToHandle[index] = swappedContact;
			}

			if (hasValues)
				constraints.pop_back();

			indexToHandle.pop_back();

			return true;
		}

		void Clear()
		{
			indexToHandle.clear();
			constraints.clear();
		}
	};
}