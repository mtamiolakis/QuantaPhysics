#pragma once

#include <vector>
#include <type_traits>

#include <Quanta/Handles/ContactConstraintHandle.h>
#include <Quanta/Collisions/Contacts/ContactConstraint.h>

namespace Quanta
{
	template <typename T, typename = void>
	struct ContactConstraintTypeSet
	{
		std::vector<ContactConstraintHandle> indexToHandle;
		std::vector<T> constraints;

		uint32_t Size() const
		{
			return (uint32_t)indexToHandle.size();
		}

		uint32_t Add(const T& joint, ContactConstraintHandle handle)
		{
			const int index = (int)constraints.size();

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
			if ((uint32_t)index >= Size())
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

	// Soft element contacts: values only. Their pair's SoftContactConstraint finds them by index.
	template <typename T>
	struct ContactConstraintTypeSet<T, std::enable_if_t<IsSoftElementContact<T>>>
	{
		std::vector<T> constraints;

		uint32_t Size() const
		{
			return (uint32_t)constraints.size();
		}

		uint32_t Append(const T& constraint)
		{
			const uint32_t index = (uint32_t)constraints.size();
			constraints.push_back(constraint);
			return index;
		}

		// Copies a run of another set's elements to the end of this one, and returns where it starts here.
		uint32_t AppendRange(const ContactConstraintTypeSet& source, const ContactRange range)
		{
			const uint32_t first = (uint32_t)constraints.size();
			constraints.insert(constraints.end(), source.constraints.begin() + range.first, source.constraints.begin() + range.first + range.count);
			return first;
		}

		void Clear()
		{
			constraints.clear();
		}
	};
}