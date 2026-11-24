#pragma once

#include <Quanta/Solver/Wide/SolverConstraint.h>
#include <Quanta/Solver/Wide/Contacts/ContactConstraintLanes.h>
#include <Quanta/Solver/Wide/GatherScatter/RigidbodyGatherScatter.h>
#include <Quanta/Handles/ContactConstraintHandle.h>
#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Diagnostics/Assert.h>

namespace Quanta
{
	// W rigid contacts of one type and size, side by side. Lanes 0 .. count - 1 are used, the rest are padding.
	// The contact's SolverConstraintTraits gives Data, Set, Get, Copy and Pad.
	template <typename Traits, int W>
	struct alignas(W * sizeof(float)) ContactConstraintBundle
	{
		using ContactTraits = Traits;
		using Source = typename Traits::Source;
		static constexpr int kLanes = W;

		typename Traits::template Data<W> data;
		RigidbodyState* bodiesA[W];   // The dummy body for a static side and for padding
		RigidbodyState* bodiesB[W];
		OwnerHandle ownersA[W];
		OwnerHandle ownersB[W];
		int32_t handles[W];
		int count = 0;

		ContactConstraintBundle()
		{
			for (int lane = 0; lane < W; lane++)
				PadLane(lane);
		}

		bool IsFull() const { return count == W; }
		bool IsEmpty() const { return count == 0; }

		// Adds a contact in the next free lane and returns that lane.
		int Add(const Source& contact, const ContactConstraintHandle handle)
		{
			QT_ASSERT(!IsFull(), "The bundle is full");

			const int lane = count++;
			SetLane(lane, contact);
			handles[lane] = (int)handle;
			return lane;
		}

		// Copies a contact from another bundle into the next free lane and returns that lane.
		int AddFrom(const ContactConstraintBundle& from, const int fromLane)
		{
			QT_ASSERT(!IsFull(), "The bundle is full");
			QT_ASSERT(fromLane >= 0 && fromLane < from.count, "Copying from a lane that isn't used");

			const int lane = count++;
			CopyLane(lane, from, fromLane);
			return lane;
		}

		// Removes the given lane by swapping it with the last lane.
		// Returns the lane that moved into the removed lane's slot, or -1 when the removed lane was the last one.
		int RemoveSwapBack(const int lane)
		{
			QT_ASSERT(lane >= 0 && lane < count, "Not a used lane");

			const int last = --count;
			int moved = -1;

			if (lane != last)
			{
				CopyLane(lane, *this, last);
				moved = last;
			}

			PadLane(last);
			return moved;
		}

		// Replaces the contact in a used lane. Its bodies are set separately.
		void SetLane(const int lane, const Source& contact)
		{
			QT_ASSERT(lane >= 0 && lane < count, "Not a used lane");

			Traits::Set(data, lane, contact);
			ownersA[lane] = contact.ownerA;
			ownersB[lane] = contact.ownerB;
		}

		// The contact in a used lane, as its plain struct.
		Source GetLane(const int lane) const
		{
			Source contact = Traits::Get(data, lane);
			contact.ownerA = ownersA[lane];
			contact.ownerB = ownersB[lane];
			return contact;
		}

	private:
		void CopyLane(const int lane, const ContactConstraintBundle& from, const int fromLane)
		{
			Traits::Copy(data, lane, from.data, fromLane);
			bodiesA[lane] = from.bodiesA[fromLane];
			bodiesB[lane] = from.bodiesB[fromLane];
			ownersA[lane] = from.ownersA[fromLane];
			ownersB[lane] = from.ownersB[fromLane];
			handles[lane] = from.handles[fromLane];
		}

		void PadLane(const int lane)
		{
			Traits::Pad(data, lane);
			bodiesA[lane] = DummyRigidbody();
			bodiesB[lane] = DummyRigidbody();
			ownersA[lane] = OwnerHandle();
			ownersB[lane] = OwnerHandle();
			handles[lane] = -1;
		}
	};
}