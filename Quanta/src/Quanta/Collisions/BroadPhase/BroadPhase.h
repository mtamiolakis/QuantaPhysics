#pragma once

#include <Quanta/Collections/BinaryBVH/BinaryBVH.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/BroadPhase/BroadPhaseProxyIndex.h>
#include <Quanta/Collisions/ColliderPair.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/CollisionMatrix.h>
#include <Quanta/Collisions/CollisionFilter.h>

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

		struct ColliderInfo
		{
			ColliderHandle collider;
			OwnerHandle owner;
			uint8_t flags = 0; // Collision layer, trigger.

			ColliderInfo(ColliderHandle col, OwnerHandle owner, int layer, bool isTrigger)
				: collider(col), owner(owner), flags(0)
			{
				SetLayer(layer);
				SetIsTrigger(isTrigger);
			}

			uint8_t GetLayer() const
			{
				return (uint8_t)(flags & 0b00011111);
			}

			void SetLayer(uint8_t layer)
			{
				// Layers 0-31 use the low 5 bits; keep the other flags (trigger, ...).
				flags = (uint8_t)((flags & ~0b00011111) | (layer & 0b00011111));
			}

			bool GetIsTrigger() const
			{
				return (bool)(flags & 0b00100000);
			}

			void SetIsTrigger(bool isTrigger)
			{
				if (isTrigger)
					flags |= 0b00100000;
				else
					flags &= ~0b00100000;
			}
		};

		struct ProxyTree
		{
			Collections::BoundingVolumeHierarchy tree;
			std::vector<ColliderInfo> colliders; // Per leaf
		};

		ProxyTree trees[2]; // Active, static

		std::vector<ColliderPair> rigidPairs;			// Only Rigid-Rigid
		std::vector<ColliderPair> softPairs;			// Rigid-Soft & Soft-Soft

		BroadPhaseProxyIndex AddProxy(const int treeIndex, const Math::Bounds& bounds, const ColliderHandle collider, OwnerHandle owner, int layer, bool isTrigger, Collections::RefinementOptions refinement)
		{
			ProxyTree& proxyTree = trees[treeIndex];

			const int leaf = proxyTree.tree.Add(bounds, refinement);
			assert(leaf == (int)proxyTree.colliders.size());
			proxyTree.colliders.push_back(ColliderInfo(collider, owner, layer, isTrigger));


			return BroadPhaseProxyIndex(treeIndex, leaf);
		}

		static bool IsRigid(const ColliderInfo& collider)
		{
			return collider.owner.GetOwnerType() == OwnerType::Rigidbody || collider.owner.GetOwnerType() == OwnerType::None;
		}

	public:
		// TODO: Build the static tree in one go (Build) instead of adding one by one if we detect long scene load times.
		BroadPhaseProxyIndex AddActiveProxy(const Math::Bounds& bounds, const ColliderHandle collider, OwnerHandle owner, int layer, bool isTrigger, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			return AddProxy(kActiveIndex, bounds, collider, owner, layer, isTrigger, refinement);
		}

		BroadPhaseProxyIndex AddStaticProxy(const Math::Bounds& bounds, const ColliderHandle collider, OwnerHandle owner, int layer, bool isTrigger, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			return AddProxy(kStaticIndex, bounds, collider, owner, layer, isTrigger, refinement);
		}

		// Moves a proxy from active tree to static. Returns the new proxy index. 'outMovedProxy' is the proxy that took the moved proxy's initial slot.
		BroadPhaseProxyIndex MoveToStatic(const BroadPhaseProxyIndex index, BroadPhaseMovedProxy& outMovedProxy, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			// TODO: If we ever encounter large performance spikes, during sleeping, we should do a batched tree add and update

			if (index.GetTreeIndex() == kStaticIndex)
				return index;

			const ColliderInfo collInfo = trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()];
			const Math::Bounds bounds = GetBounds(index);

			outMovedProxy = RemoveProxy(index);
			return AddStaticProxy(bounds, collInfo.collider, collInfo.owner, collInfo.GetLayer(), collInfo.GetIsTrigger(), refinement);
		}

		// Moves a proxy from static tree to active. Returns the new proxy index. 'outMovedProxy' is the proxy that took the moved proxy's initial slot.
		BroadPhaseProxyIndex MoveToActive(const BroadPhaseProxyIndex index, BroadPhaseMovedProxy& outMovedProxy, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			// TODO: If we ever encounter large performance spikes, during awaking, we should do a batched tree add and update

			if (index.GetTreeIndex() == kActiveIndex)
				return index;

			const ColliderInfo colInfo = trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()];
			const Math::Bounds bounds = GetBounds(index);

			outMovedProxy = RemoveProxy(index);
			return AddActiveProxy(bounds, colInfo.collider, colInfo.owner, colInfo.GetLayer(), colInfo.GetIsTrigger(), refinement);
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
				result = { proxyTree.colliders[leaf].collider, index, true };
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

		// Updates the info of the collider in the given proxy index.
		void UpdateColliderInfo(const BroadPhaseProxyIndex index, const OwnerHandle owner, const int layer, bool isTrigger)
		{
			ColliderInfo& colInfo = trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()];
			colInfo.owner = owner;
			colInfo.SetLayer(layer);
			colInfo.SetIsTrigger(isTrigger);
		}

		// The stored (enlarged) bounds of a proxy.
		Math::Bounds GetBounds(const BroadPhaseProxyIndex index) const
		{
			return trees[index.GetTreeIndex()].tree.GetLeafBounds(index.GetLeafIndex()).ToBounds();
		}

		// Gets the bounds of all the objects in broad phase.
		Math::Bounds GetWorldBounds()
		{
			Math::Bounds b = trees[0].tree.GetBounds().ToBounds();
			b.Encapsulate(trees[1].tree.GetBounds().ToBounds());

			return b;
		}

		// Generate all pairs:
		// rigidPairs -> Rigid-Rigid
		// softPairs  -> Rigid-Soft & Soft-Soft
		void GeneratePairs(const CollisionMatrix& collisionMatrix, const CollisionFilter& collisionFilter)
		{
			ProxyTree& active = trees[kActiveIndex];
			ProxyTree& statics = trees[kStaticIndex];

			active.tree.RebuildMoved();
			statics.tree.RebuildMoved();

			rigidPairs.clear();
			softPairs.clear();

			// Filters a pair, then sorts it by type: rigid-rigid contacts are made once per step, the others every substep.
			auto addPair = [&](const ColliderInfo& colA, const ColliderInfo& colB)
				{
					// Self collision
					if (colA.owner.GetRawValue() == colB.owner.GetRawValue())
						return;

					// Triggers follow other path for checks
					if (colA.GetIsTrigger() || colB.GetIsTrigger())
						return;

					// Check collision matrix
					if (!collisionMatrix.ShouldCollide(colA.GetLayer(), colB.GetLayer()))
						return;

					// Check specific collision pairs
					if (!collisionFilter.ShouldCollide(colA.collider, colA.owner, colB.collider, colB.owner))
						return;

					std::vector<ColliderPair>& pairs = IsRigid(colA) && IsRigid(colB) ? rigidPairs : softPairs;
					pairs.push_back(ColliderPair(colA.collider, colB.collider));
				};

			active.tree.FindSelfOverlaps([&](int a, int b) { addPair(active.colliders[a], active.colliders[b]); });
			active.tree.FindOverlaps(statics.tree, [&](int a, int s) { addPair(active.colliders[a], statics.colliders[s]); });
		}

		const std::vector<ColliderPair>& GetRigidPairs() const
		{
			return rigidPairs;
		}

		const std::vector<ColliderPair>& GetSoftPairs() const
		{
			return softPairs;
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
						stopped = !visit(proxyTree.colliders[leaf].collider);
						return !stopped;
					});

				if (stopped)
					return;
			}
		}

		// Visits every active (not sleeping or static) collider whose proxy overlaps 'bounds'. 'visit' returns false to stop.
		template <typename Visit>
		void QueryActive(const Math::Bounds& bounds, Visit&& visit) const
		{
			const Simd::Bounds4 queryBounds = Simd::Bounds4::FromBounds(bounds);

			trees[kActiveIndex].tree.Query(queryBounds, [&](int leaf)
				{
					return visit(trees[kActiveIndex].colliders[leaf].collider);;
				});
		}

		// Visits every static (or sleeping) collider whose proxy overlaps 'bounds'. 'visit' returns false to stop.
		template <typename Visit>
		void QueryStatic(const Math::Bounds& bounds, Visit&& visit) const
		{
			const Simd::Bounds4 queryBounds = Simd::Bounds4::FromBounds(bounds);
			bool stopped = false;

			trees[kStaticIndex].tree.Query(queryBounds, [&](int leaf)
				{
					return visit(trees[kStaticIndex].colliders[leaf].collider);;
				});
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
						stopped = !visit(proxyTree.colliders[leaf].collider, maxT);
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
			rigidPairs.clear();
			softPairs.clear();

			for (ProxyTree& proxyTree : trees)
			{
				proxyTree.tree.Clear();
				proxyTree.colliders.clear();
			}
		}
	};
}