
#pragma once

#include <Quanta/Collections/IdPool.h>

#include <Quanta/Handles/ContactConstraintHandle.h>
#include <Quanta/Collisions/Contacts/ContactConstraintMemoryLocation.h>
#include <Quanta/Collisions/Contacts/ContactConstraint.h>
#include <Quanta/Collisions/Contacts/ContactConstraintSet.h>

#include <algorithm>

namespace Quanta
{
	class ContactConstraintCollection
	{
	private:
		Quanta::Collections::IdPool idPool;

		void SaveHandleToMemoryLocationMapping(ContactConstraintHandle handle, ContactConstraintMemoryLocation memLoc)
		{
			const size_t index = (size_t)(int)handle;

			// Ensure size
			if (index >= handleToMemoryLocation.size())
			{
				handleToMemoryLocation.resize(index + 1);
			}

			handleToMemoryLocation[index] = memLoc;
		}

	public:
		std::vector<ContactConstraintMemoryLocation> handleToMemoryLocation;

		std::vector<ContactConstraintSet> constraintSets;

		ContactConstraintCollection()
		{
			idPool = {};
			handleToMemoryLocation = {};

			// For now use 1 set. In the future we will create more for inactive.
			constraintSets = {};
			constraintSets.push_back(ContactConstraintSet());
		}

		ContactConstraintSet& GetActiveSet()
		{
			return constraintSets[0];
		}

		const ContactConstraintSet& GetActiveSet() const
		{
			return constraintSets[0];
		}

		ContactConstraintSet& GetOrCreateSet(int setIndex)
		{
			while ((int)constraintSets.size() <= setIndex)
				constraintSets.emplace_back();

			return constraintSets[setIndex];
		}

		void ReleaseSet(int setIndex)
		{
			constraintSets[setIndex].Clear();

			// TODO: If needed, also shrink memory of the set.
		}

		template <typename T>
		T& GetInternalContactConstraint(ContactConstraintHandle handle)
		{
			ContactConstraintMemoryLocation memLoc = handleToMemoryLocation[handle];
			return constraintSets[memLoc.GetSetIndex()].GetTypeSet<T>().constraints[memLoc.GetIndex()];
		}

		// Adds the constraint to a set (the active one by default) and returns its handle.
		template <typename T>
		ContactConstraintHandle Add(const T& contactConstraint)
		{
			const ContactConstraintHandle handle(idPool.Get());

			const uint32_t index = GetActiveSet().GetTypeSet<T>().Add(contactConstraint, handle);
			SaveHandleToMemoryLocationMapping(handle, ContactConstraintMemoryLocation(0, (int)T::Type, (int)index));

			return handle;
		}

		void Remove(const ContactConstraintHandle handle)
		{
			ContactConstraintMemoryLocation memLoc = handleToMemoryLocation[handle];

			// Remove from collection
			ContactConstraintSet& set = constraintSets[memLoc.GetSetIndex()];
			ContactConstraintHandle swappedConstraintHandle;
			if (set.RemoveAtSwapBack(memLoc.GetType(), memLoc.GetIndex(), swappedConstraintHandle))
			{
				// Fix the swapped body handle (index -> removed body index)
				if (swappedConstraintHandle.IsValid())
					handleToMemoryLocation[swappedConstraintHandle].SetIndex(memLoc.GetIndex());

				// Invalidate the removed body's memory location.
				handleToMemoryLocation[handle].Invalidate();
				idPool.Release(handle);
			}
		}

		void MoveToSet(const ContactConstraintHandle handle, const int toSetIndex)
		{
			ContactConstraintMemoryLocation& location = handleToMemoryLocation[handle];
			const int type = location.GetType();
			const int fromSetIndex = location.GetSetIndex();
			const int index = location.GetIndex();

			if (fromSetIndex == toSetIndex)
				return;

			ContactConstraintSet& from = constraintSets[fromSetIndex];
			ContactConstraintSet& to = constraintSets[toSetIndex];

			const uint32_t newIndex = to.AddFrom(from, type, index);

			ContactConstraintHandle swapped;
			from.RemoveAtSwapBack(type, index, swapped);

			if (swapped.IsValid())
				handleToMemoryLocation[swapped].SetIndex(index);

			location = ContactConstraintMemoryLocation(toSetIndex, type, (int)newIndex);
		}

		/// <summary>
		/// Gets the total number of constraints.
		/// </summary>
		int Size() const
		{
			int res = 0;
			for (int i = 0; i < constraintSets.size(); i++)
			{
				const ContactConstraintSet& set = constraintSets[i];
				res += set.Size();
			}

			return res;
		}

		/// <summary>
		/// Removes all constraints from the collection.
		/// </summary>
		void Clear()
		{
			for (int i = 0; i < constraintSets.size(); i++)
			{
				ContactConstraintSet& set = constraintSets[i];
				set.Clear();
			}

			constraintSets.clear();
			constraintSets.push_back(ContactConstraintSet()); //TODO: Check later.

			idPool.Clear();
		}

		// Removes every constraint of one type from a set, releasing their handles.
		template <typename T>
		void ClearType(int setIndex = 0)
		{
			ContactConstraintTypeSet<T>& typeSet = constraintSets[setIndex].GetTypeSet<T>();

			for (const ContactConstraintHandle handle : typeSet.indexToHandle)
			{
				handleToMemoryLocation[handle].Invalidate();
				idPool.Release(handle);
			}

			typeSet.Clear();
		}

		bool ConstraintExists(const ContactConstraintHandle handle) const
		{
			return handleToMemoryLocation.size() > handle && handleToMemoryLocation[handle].IsValid();
		}
	};
}