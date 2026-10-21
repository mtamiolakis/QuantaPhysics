#pragma once

#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/OwnerHandle.h>

#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace Quanta
{
	// Pairs that never collide, on top of the layer matrix:
	// collider pairs the user ignores, and bodies connected by a joint.
	class CollisionFilter
	{
	public:
		// ------ Ignored collider pairs ------

		void SetIgnored(ColliderHandle a, ColliderHandle b, bool ignore)
		{
			const uint64_t key = PairKey((uint32_t)(int)a, (uint32_t)(int)b);
			if (ignore)
				ignoredColliders.insert(key);
			else
				ignoredColliders.erase(key);
		}

		bool IsIgnored(ColliderHandle a, ColliderHandle b) const
		{
			return !ignoredColliders.empty() && ignoredColliders.count(PairKey((uint32_t)(int)a, (uint32_t)(int)b)) != 0;
		}

		// Forgets every ignored pair of a removed collider: its handle will be reused.
		void OnColliderRemoved(ColliderHandle collider)
		{
			const uint32_t id = (uint32_t)(int)collider;
			for (auto it = ignoredColliders.begin(); it != ignoredColliders.end(); )
			{
				if ((uint32_t)(*it >> 32) == id || (uint32_t)*it == id)
					it = ignoredColliders.erase(it);
				else
					++it;
			}
		}

		// ------ Bodies connected by joints ------

		// The joint stops collision between its two bodies until it's removed.
		void OnJointAdded(JointHandle joint, OwnerHandle a, OwnerHandle b)
		{
			if (a.GetRawValue() == b.GetRawValue())
				return;   // one body: its colliders never collide with each other anyway

			const uint64_t key = PairKey(a.GetRawValue(), b.GetRawValue());
			disabledOwners[key]++;
			jointOwners[(int)joint] = key;
		}

		void OnJointRemoved(JointHandle joint)
		{
			const auto it = jointOwners.find((int)joint);
			if (it == jointOwners.end())
				return;   // the joint allowed collision: nothing to undo

			// Other joints between the same bodies may still disable it.
			const auto owners = disabledOwners.find(it->second);
			if (owners != disabledOwners.end() && --owners->second == 0)
				disabledOwners.erase(owners);

			jointOwners.erase(it);
		}

		bool AreOwnersDisabled(OwnerHandle a, OwnerHandle b) const
		{
			return !disabledOwners.empty() && disabledOwners.count(PairKey(a.GetRawValue(), b.GetRawValue())) != 0;
		}

		// ------ Query ------

		bool ShouldCollide(ColliderHandle a, OwnerHandle ownerA, ColliderHandle b, OwnerHandle ownerB) const
		{
			return !IsIgnored(a, b) && !AreOwnersDisabled(ownerA, ownerB);
		}

		void Clear()
		{
			ignoredColliders.clear();
			disabledOwners.clear();
			jointOwners.clear();
		}

	private:
		// Order-independent: (a, b) and (b, a) give the same key.
		static uint64_t PairKey(uint32_t a, uint32_t b)
		{
			if (a > b)
				std::swap(a, b);
			return ((uint64_t)a << 32) | b;
		}

		std::unordered_set<uint64_t> ignoredColliders;
		std::unordered_map<uint64_t, int> disabledOwners;   // owner pair -> how many joints disable it
		std::unordered_map<int, uint64_t> jointOwners;      // joint -> the owner pair it disabled
	};
}