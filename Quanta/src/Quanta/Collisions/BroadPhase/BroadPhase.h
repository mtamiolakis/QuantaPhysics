#pragma once

#include <Quanta/Collections/BinaryBVH/BinaryBVH.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/BroadPhase/BroadPhaseProxyIndex.h>
#include <Quanta/Collisions/BroadPhase/BroadPhasePair.h>
#include <Quanta/Handles/ColliderHandle.h>

#include <vector>

namespace Quanta
{
	// The proxy that took a removed proxy's index. Its collider must store the new index.
	struct BroadPhaseMovedProxy
	{
		ColliderHandle collider = {};
		BroadPhaseProxyIndex proxy = {};
		bool moved = false;
	};

	class BroadPhase
	{
	private:
		static constexpr int kActiveIndex = 0;
		static constexpr int kStaticIndex = 1;

		struct ProxyTree
		{
			Collections::BoundingVolumeHierarchy tree;
			std::vector<ColliderHandle> colliders; // Per leaf
		};

		ProxyTree trees[2]; // Active, static
		std::vector<BroadPhasePair> broadPhasePairs;

		BroadPhaseProxyIndex AddProxy(const int treeIndex, const Math::Bounds& bounds, const ColliderHandle collider, Collections::RefinementOptions refinement)
		{
			ProxyTree& proxyTree = trees[treeIndex];

			const int leaf = proxyTree.tree.Add(bounds, refinement);
			assert(leaf == (int)proxyTree.colliders.size());
			proxyTree.colliders.push_back(collider);

			return BroadPhaseProxyIndex(treeIndex, leaf);
		}

	public:
		// TODO: Build the static tree in one go (Build) instead of adding one by one if we detect long scene load times.
		BroadPhaseProxyIndex AddActiveProxy(const Math::Bounds& bounds, const ColliderHandle collider, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			return AddProxy(kActiveIndex, bounds, collider, refinement);
		}

		BroadPhaseProxyIndex AddStaticProxy(const Math::Bounds& bounds, const ColliderHandle collider, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			return AddProxy(kStaticIndex, bounds, collider, refinement);
		}

		// Moves a proxy from active tree to static. Returns the new proxy index. 'outMovedProxy' is the proxy that took the moved proxy's initial slot.
		BroadPhaseProxyIndex MoveToStatic(const BroadPhaseProxyIndex index, BroadPhaseMovedProxy& outMovedProxy, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			// TODO: If we ever encounter large performance spikes, during sleeping, we should do a batched tree add and update

			if (index.GetTreeIndex() == kStaticIndex)
				return index;

			const ColliderHandle collider = trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()];
			const Math::Bounds bounds = GetBounds(index);

			outMovedProxy = RemoveProxy(index);
			return AddStaticProxy(bounds, collider, refinement);
		}

		// Moves a proxy from static tree to active. Returns the new proxy index. 'outMovedProxy' is the proxy that took the moved proxy's initial slot.
		BroadPhaseProxyIndex MoveToActive(const BroadPhaseProxyIndex index, BroadPhaseMovedProxy& outMovedProxy, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			// TODO: If we ever encounter large performance spikes, during awaking, we should do a batched tree add and update

			if (index.GetTreeIndex() == kActiveIndex)
				return index;

			const ColliderHandle collider = trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()];
			const Math::Bounds bounds = GetBounds(index);

			outMovedProxy = RemoveProxy(index);
			return AddActiveProxy(bounds, collider, refinement);
		}

		// Removes a proxy. The last proxy of its tree takes its index.
		BroadPhaseMovedProxy RemoveProxy(const BroadPhaseProxyIndex index)
		{
			ProxyTree& proxyTree = trees[index.GetTreeIndex()];
			const int leaf = index.GetLeafIndex();
			const int movedFrom = proxyTree.tree.RemoveAtSwapBack(leaf);

			BroadPhaseMovedProxy result;
			if (movedFrom >= 0)
			{
				proxyTree.colliders[leaf] = proxyTree.colliders[movedFrom];
				result = { proxyTree.colliders[leaf], index, true };
			}

			proxyTree.colliders.pop_back();
			return result;
		}

		// Keeps a proxy's stored bounds around 'bounds', grown by 'margin'. The tree only changes when the collider
		// leaves its stored bounds, or they are much larger than needed.
		void UpdateProxy(const BroadPhaseProxyIndex index, const Math::Bounds& bounds, const float margin)
		{
			using namespace Simd;

			ProxyTree& proxyTree = trees[index.GetTreeIndex()];
			const int leaf = index.GetLeafIndex();

			const Bounds4 tight = Bounds4::FromBounds(bounds);
			const Bounds4 stored = proxyTree.tree.GetLeafBounds(leaf);

			Bounds4 largest = tight;
			largest.Expand(4.0f * margin);

			if (stored.Contains(tight) && largest.Contains(stored))
				return;

			Bounds4 enlarged = tight;
			enlarged.Expand(margin);
			proxyTree.tree.MoveLeaf(leaf, enlarged);
		}

		// The stored (enlarged) bounds of a proxy.
		Math::Bounds GetBounds(const BroadPhaseProxyIndex index) const
		{
			return trees[index.GetTreeIndex()].tree.GetLeafBounds(index.GetLeafIndex()).ToBounds();
		}

		// TODO: Run the rebuilds as a task alongside the narrow phase if we detect large spikes in the broad phase.
		void GeneratePairs()
		{
			ProxyTree& active = trees[kActiveIndex];
			ProxyTree& statics = trees[kStaticIndex];

			active.tree.RebuildMoved();
			statics.tree.RebuildMoved();

			broadPhasePairs.clear();

			active.tree.FindSelfOverlaps([&](int a, int b)
				{
					broadPhasePairs.push_back({ active.colliders[a], active.colliders[b] });
				});

			active.tree.FindOverlaps(statics.tree, [&](int a, int s)
				{
					broadPhasePairs.push_back({ active.colliders[a], statics.colliders[s] });
				});
		}

		const std::vector<BroadPhasePair>& GetPairs() const
		{
			return broadPhasePairs;
		}

		// Calls f(bounds, isStatic) for every proxy's stored bounds.
		template <typename F>
		void ForEachProxyBounds(F&& f) const
		{
			for (int t = 0; t < 2; t++)
				trees[t].tree.ForEachLeafBounds([&](int, const Simd::Bounds4& bounds) { f(bounds.ToBounds(), t == kStaticIndex); });
		}

		// Calls f(bounds, depth, isStatic) for every internal node of the trees.
		template <typename F>
		void ForEachTreeNodeBounds(F&& f) const
		{
			for (int t = 0; t < 2; t++)
				trees[t].tree.ForEachNodeBounds([&](const Simd::Bounds4& bounds, int depth) { f(bounds.ToBounds(), depth, t == kStaticIndex); });
		}

		// Visits every collider whose proxy overlaps 'bounds'. 'visit' returns false to stop.
		template <typename Visit>
		void Query(const Math::Bounds& bounds, Visit&& visit) const
		{
			const Simd::Bounds4 queryBounds = Simd::Bounds4::FromBounds(bounds);
			bool stopped = false;

			for (const ProxyTree& proxyTree : trees)
			{
				proxyTree.tree.Query(queryBounds, [&](int leaf)
					{
						stopped = !visit(proxyTree.colliders[leaf]);
						return !stopped;
					});

				if (stopped)
					return;
			}
		}

		// Visits every collider whose proxy the ray enters within its distance, roughly nearest first.
		// visit(collider, maxDistance) may shorten maxDistance, and returns false to stop.
		template <typename Visit>
		void Raycast(const Math::Ray& ray, Visit&& visit) const
		{
			float maxDistance = ray.distance;
			bool stopped = false;

			for (const ProxyTree& proxyTree : trees)
			{
				proxyTree.tree.Raycast(ray.origin, ray.direction, maxDistance, [&](int leaf, float& maxT)
					{
						stopped = !visit(proxyTree.colliders[leaf], maxT);
						maxDistance = maxT;
						return !stopped;
					});

				if (stopped)
					return;
			}
		}

		void Validate() const
		{
			for (const ProxyTree& proxyTree : trees)
			{
				proxyTree.tree.Validate();
				assert((int)proxyTree.colliders.size() == proxyTree.tree.LeafCount());
			}
		}

		void Clear()
		{
			broadPhasePairs.clear();

			for (ProxyTree& proxyTree : trees)
			{
				proxyTree.tree.Clear();
				proxyTree.colliders.clear();
			}
		}
	};
}