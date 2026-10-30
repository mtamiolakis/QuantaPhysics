#pragma once

#include <Quanta/Collections/IdPool.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/BroadPhase/BroadPhaseProxyIndex.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/BroadPhase/BroadPhasePair.h>

#include <vector>

#include <Quanta//Profiler/Profiler.h>

namespace Quanta
{
	class BroadPhase
	{
	private:
		static const unsigned int kActiveIndex = 0;
		static const unsigned int kStaticIndex = 1;

		std::vector<BroadPhasePair> broadPhasePairs;

		struct ProxyArray // TODO: Switch to tree later.
		{
			Collections::IdPool idPool;

			std::vector<Math::Bounds> bounds;
			std::vector<bool> isSlotUsed; // TODO: Later, pack any collider data into a common packedValue.
			std::vector<ColliderHandle> collider;

			ProxyArray() = default;
		
			int Add(const Math::Bounds& b, const ColliderHandle col)
			{
				const size_t index = idPool.Get();

				// Ensure size
				if (index >= bounds.size())
				{
					bounds.resize(index + 1);
					collider.resize(index + 1);
					isSlotUsed.resize(index + 1);
				}

				bounds[index] = b;
				collider[index] = col;
				isSlotUsed[index] = true;

				return (int)index;
			}

			void Remove(int index)
			{
				idPool.Release(index);
				isSlotUsed[index] = false;
			}
		
			void Clear()
			{
				bounds.clear();
				isSlotUsed.clear();
				collider.clear();
				idPool.Clear();
			}
		};

		std::vector<ProxyArray> proxies;

	public:
		BroadPhase()
		{
			proxies.push_back(ProxyArray()); // 0 Active proxies
			proxies.push_back(ProxyArray()); // 1 Static proxies

			broadPhasePairs = {};
		}

		BroadPhaseProxyIndex AddActiveProxy(const Math::Bounds& bounds, const ColliderHandle collider)
		{
			return BroadPhaseProxyIndex(kActiveIndex, proxies[kActiveIndex].Add(bounds, collider));
		}

		BroadPhaseProxyIndex AddStaticProxy(const Math::Bounds& bounds, const ColliderHandle collider)
		{
			return BroadPhaseProxyIndex(kStaticIndex, proxies[kStaticIndex].Add(bounds, collider));
		}

		BroadPhaseProxyIndex MoveToStatic(const BroadPhaseProxyIndex& index)
		{
			const int leaf = index.GetLeafIndex();
			const BroadPhaseProxyIndex moved = AddStaticProxy(proxies[kActiveIndex].bounds[leaf], proxies[kActiveIndex].collider[leaf]);

			proxies[kActiveIndex].Remove(leaf);

			return moved;
		}

		BroadPhaseProxyIndex MoveToActive(const BroadPhaseProxyIndex index)
		{
			const int leaf = index.GetLeafIndex();
			const BroadPhaseProxyIndex moved = AddActiveProxy(proxies[kStaticIndex].bounds[leaf], proxies[kStaticIndex].collider[leaf]);

			proxies[kStaticIndex].Remove(leaf);

			return moved;
		}

		void RemoveProxy(const BroadPhaseProxyIndex index)
		{
			proxies[index.GetTreeIndex()].Remove(index.GetLeafIndex());
		}

		void UpdateProxy(const BroadPhaseProxyIndex index, const Math::Bounds& b)
		{
			assert(index.GetTreeIndex() == kActiveIndex); // Only update active proxies.
			assert(proxies[index.GetTreeIndex()].isSlotUsed[index.GetLeafIndex()]);

			proxies[index.GetTreeIndex()].bounds[index.GetLeafIndex()] = b;
		}
	
		Math::Bounds GetBounds(const BroadPhaseProxyIndex index) const
		{
			assert(proxies[index.GetTreeIndex()].isSlotUsed[index.GetLeafIndex()]);

			return proxies[index.GetTreeIndex()].bounds[index.GetLeafIndex()];
		}

		void GeneratePairs()
		{
			const ProxyArray& active = proxies[kActiveIndex];
			const ProxyArray& statics = proxies[kStaticIndex];

			// Clear the pairs
			broadPhasePairs.clear();

			for (size_t i = 0; i < active.bounds.size(); i++)
			{
				if (!active.isSlotUsed[i])
					continue;

				// Active against active. Starting at i + 1 reports each pair once.
				for (size_t j = i + 1; j < active.bounds.size(); j++)
				{
					if (active.isSlotUsed[j] && active.bounds[i].Overlaps(active.bounds[j]))
						broadPhasePairs.push_back({ active.collider[i], active.collider[j] });
				}

				// Active against static.
				for (size_t j = 0; j < statics.bounds.size(); j++)
				{
					if (statics.isSlotUsed[j] && active.bounds[i].Overlaps(statics.bounds[j]))
						broadPhasePairs.push_back({ active.collider[i], statics.collider[j] });
				}
			}
		}
	
		const std::vector<BroadPhasePair>& GetPairs() const
		{
			return broadPhasePairs;
		}

		// Visits every active proxy whose bounds pass 'test'. 'visit' returns false to stop the query.
		// Returns false, if the query reached the end without stopping. (Usually no result was found)
		template <typename Test, typename Visit>
		bool QueryActive(Test&& test, Visit&& visit) const
		{
			const ProxyArray& tree = proxies[kActiveIndex];
			for (size_t i = 0; i < tree.bounds.size(); i++)
			{
				if (tree.isSlotUsed[i] && test(tree.bounds[i]) && !visit(tree.collider[i]))
				{
					return true;
				}
			}

			return false;
		}

		// Visits every static proxy whose bounds pass 'test'. 'visit' returns false to stop the query.
		// Returns false, if the query reached the end without stopping. (Usually no result was found)
		template <typename Test, typename Visit>
		bool QueryStatic(Test&& test, Visit&& visit) const
		{
			const ProxyArray& tree = proxies[kStaticIndex];
			for (size_t i = 0; i < tree.bounds.size(); i++)
			{
				if (tree.isSlotUsed[i] && test(tree.bounds[i]) && !visit(tree.collider[i]))
				{
					return true;
				}
			}

			return false;
		}

		// Visits every proxy whose bounds pass 'test'. 'visit' returns false to stop the query.
		template <typename Test, typename Visit>
		void Query(Test&& test, Visit&& visit) const
		{
			if(!QueryActive(test, visit))
				QueryStatic(test, visit);
		}
	
		void Clear()
		{
			broadPhasePairs.clear();

			for (int i = 0; i < proxies.size(); i++)
			{
				proxies[i].Clear();
			}
		}
	};
}