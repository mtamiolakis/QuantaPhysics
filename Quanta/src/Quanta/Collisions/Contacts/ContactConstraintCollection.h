
#pragma once

#include <Quanta/Collections/IdPool.h>

#include <Quanta/Handles/ContactConstraintHandle.h>
#include <Quanta/Collisions/Contacts/ContactConstraintMemoryLocation.h>
#include <Quanta/Collisions/Contacts/ContactConstraint.h>
#include <Quanta/Collisions/Contacts/ContactConstraintSet.h>
#include <Quanta/Collisions/Contacts/ContactSolverStorage.h>
#include <Quanta/Diagnostics/Assert.h>

#include <algorithm>
#include <type_traits>

namespace Quanta
{
	// The two owners of a contact. They never change while the contact exists.
	struct ContactOwners
	{
		OwnerHandle a;
		OwnerHandle b;
	};

	class ContactConstraintCollection
	{
	private:
		Quanta::Collections::IdPool idPool;
		ContactSolverStorage* solverStorage = nullptr;
		std::vector<ContactOwners> handleToOwners;   // Rigid contacts and soft pair records

		template <typename T>
		static constexpr bool IsRigidContact = std::is_same_v<T, RigidRigidContactConstraint> || std::is_same_v<T, RigidRigidNonConvexContactConstraint>;

		template <typename T>
		static constexpr bool HasOwners = IsRigidContact<T> || std::is_same_v<T, SoftContactConstraint>;

		static bool IsRigidType(const int type)
		{
			return type == (int)ContactConstraintType::RigidRigid || type == (int)ContactConstraintType::RigidRigidNonConvex;
		}

		// Sleeping copies the lane to a struct, waking copies the struct back to a lane.
		template <typename T>
		void MoveRigidToSet(const ContactConstraintHandle handle, const int toSetIndex)
		{
			ContactConstraintMemoryLocation& location = handleToMemoryLocation[handle];
			const int type = location.GetType();
			const int fromSetIndex = location.GetSetIndex();
			const int index = location.GetIndex();

			ContactConstraintTypeSet<T>& from = constraintSets[fromSetIndex].GetTypeSet<T>();
			ContactConstraintTypeSet<T>& to = constraintSets[toSetIndex].GetTypeSet<T>();

			uint32_t newIndex;
			if (fromSetIndex == 0)
			{
				T contact;
				solverStorage->ReadContact(handle, contact);
				solverStorage->RemoveContact(handle);
				newIndex = to.Add(contact, handle);
			}
			else if (toSetIndex == 0)
			{
				solverStorage->AddContact(handle, from.constraints[index]);
				newIndex = to.AddHandle(handle);
			}
			else
			{
				newIndex = to.AddFrom(from, index);
			}

			ContactConstraintHandle swapped;
			from.RemoveAtSwapBack(index, swapped);

			if (swapped.IsValid())
				handleToMemoryLocation[swapped].SetIndex(index);

			location = ContactConstraintMemoryLocation(toSetIndex, type, (int)newIndex);
		}

		template <typename E>
		static void MoveSoftElements(const ContactConstraintSet& from, ContactConstraintSet& to, SoftContactConstraint& record)
		{
			ContactRange& range = record.ranges[SoftElementTypeIndex(E::Type)];
			if (range.count > 0)
				range.first = to.GetTypeSet<E>().AppendRange(from.GetTypeSet<E>(), range);
		}

		// A soft pair's record takes its element contacts with it.
		void MoveSoftToSet(const ContactConstraintHandle handle, const int toSetIndex)
		{
			ContactConstraintMemoryLocation& location = handleToMemoryLocation[handle];
			const int fromSetIndex = location.GetSetIndex();
			const int index = location.GetIndex();

			ContactConstraintSet& from = constraintSets[fromSetIndex];
			ContactConstraintSet& to = constraintSets[toSetIndex];

			SoftContactConstraint record = from.GetTypeSet<SoftContactConstraint>().constraints[index];
			MoveSoftElements<RigidParticleContactConstraint>(from, to, record);
			MoveSoftElements<RigidSegmentContactConstraint>(from, to, record);
			MoveSoftElements<RigidTriangleContactConstraint>(from, to, record);
			MoveSoftElements<ParticleParticleContactConstraint>(from, to, record);
			MoveSoftElements<ParticleSegmentContactConstraint>(from, to, record);
			MoveSoftElements<ParticleTriangleContactConstraint>(from, to, record);
			MoveSoftElements<SegmentSegmentContactConstraint>(from, to, record);

			const uint32_t newIndex = to.GetTypeSet<SoftContactConstraint>().Add(record, handle);

			ContactConstraintHandle swapped;
			from.RemoveAtSwapBack((int)ContactConstraintType::Soft, index, swapped);

			if (swapped.IsValid())
				handleToMemoryLocation[swapped].SetIndex(index);

			location = ContactConstraintMemoryLocation(toSetIndex, (int)ContactConstraintType::Soft, (int)newIndex);
		}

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

		void SetSolverStorage(ContactSolverStorage* storage)
		{
			solverStorage = storage;
		}

		const ContactSolverStorage& GetSolverStorage() const
		{
			return *solverStorage;
		}

		ContactSolverStorage& GetSolverStorage()
		{
			return *solverStorage;
		}

		bool IsActive(const ContactConstraintHandle handle) const
		{
			return handleToMemoryLocation[handle].GetSetIndex() == 0;
		}

		const ContactOwners& GetOwners(const ContactConstraintHandle handle) const
		{
			return handleToOwners[(size_t)(int)handle];
		}

		ContactConstraintSet& GetActiveSet()
		{
			return constraintSets[0];
		}

		const ContactConstraintSet& GetActiveSet() const
		{
			return constraintSets[0];
		}

		const ContactConstraintSet& GetSetOf(const ContactConstraintHandle handle) const
		{
			return constraintSets[handleToMemoryLocation[handle].GetSetIndex()];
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
			QT_ASSERT(!IsRigidContact<T> || memLoc.GetSetIndex() != 0, "Awake rigid contacts live in the solver's lanes: use ReadContactConstraint");
			return constraintSets[memLoc.GetSetIndex()].GetTypeSet<T>().constraints[memLoc.GetIndex()];
		}

		template <typename T>
		const T& GetInternalContactConstraint(ContactConstraintHandle handle) const
		{
			const ContactConstraintMemoryLocation memLoc = handleToMemoryLocation[handle];
			QT_ASSERT(!IsRigidContact<T> || memLoc.GetSetIndex() != 0, "Awake rigid contacts live in the solver's lanes: use ReadContactConstraint");
			return constraintSets[memLoc.GetSetIndex()].GetTypeSet<T>().constraints[memLoc.GetIndex()];
		}

		// A copy of the contact (either from the solver lanes, or directly from the collection).
		template <typename T>
		T ReadContactConstraint(ContactConstraintHandle handle) const
		{
			if constexpr (IsRigidContact<T>)
			{
				if (IsActive(handle))
				{
					T contact;
					solverStorage->ReadContact(handle, contact);
					return contact;
				}
			}

			return GetInternalContactConstraint<T>(handle);
		}

		ContactConstraintType GetType(const ContactConstraintHandle handle) const
		{
			return (ContactConstraintType)handleToMemoryLocation[handle].GetType();
		}

		// Adds the constraint to a set (the active one by default) and returns its handle.
		template <typename T>
		ContactConstraintHandle Add(const T& contactConstraint)
		{
			static_assert(!IsSoftElementContact<T>, "oft element contacts have no handles: they are appended to their set's type array");

			const ContactConstraintHandle handle(idPool.Get());

			if constexpr (HasOwners<T>)
			{
				if ((size_t)(int)handle >= handleToOwners.size())
					handleToOwners.resize((size_t)(int)handle + 1);

				handleToOwners[(size_t)(int)handle] = { contactConstraint.ownerA, contactConstraint.ownerB };
			}

			uint32_t index;
			if constexpr (IsRigidContact<T>)
			{
				QT_ASSERT(solverStorage != nullptr, "Rigid contacts need the solver's storage");

				index = GetActiveSet().GetTypeSet<T>().AddHandle(handle);
				solverStorage->AddContact(handle, contactConstraint);
			}
			else
			{
				index = GetActiveSet().GetTypeSet<T>().Add(contactConstraint, handle);
			}

			SaveHandleToMemoryLocationMapping(handle, ContactConstraintMemoryLocation(0, (int)T::Type, (int)index));

			return handle;
		}

		void Remove(const ContactConstraintHandle handle)
		{
			ContactConstraintMemoryLocation memLoc = handleToMemoryLocation[handle];

			// An awake rigid contact's values are in the solver.
			if (memLoc.GetSetIndex() == 0 && IsRigidType(memLoc.GetType()))
				solverStorage->RemoveContact(handle);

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

			if (type == (int)ContactConstraintType::RigidRigid)
			{
				MoveRigidToSet<RigidRigidContactConstraint>(handle, toSetIndex);
				return;
			}

			if (type == (int)ContactConstraintType::RigidRigidNonConvex)
			{
				MoveRigidToSet<RigidRigidNonConvexContactConstraint>(handle, toSetIndex);
				return;
			}

			if (type == (int)ContactConstraintType::Soft)
			{
				MoveSoftToSet(handle, toSetIndex);
				return;
			}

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

			handleToOwners.clear();
			idPool.Clear();
		}

		// Removes every constraint of one type from a set, releasing their handles.
		template <typename T>
		void ClearType(int setIndex = 0)
		{
			auto& typeSet = constraintSets[setIndex].GetTypeSet<T>();

			if constexpr (!IsSoftElementContact<T>)
			{
				for (const ContactConstraintHandle handle : typeSet.indexToHandle)
				{
					handleToMemoryLocation[handle].Invalidate();
					idPool.Release(handle);
				}
			}

			typeSet.Clear();
		}

		bool ConstraintExists(const ContactConstraintHandle handle) const
		{
			return handleToMemoryLocation.size() > handle && handleToMemoryLocation[handle].IsValid();
		}
	};
}