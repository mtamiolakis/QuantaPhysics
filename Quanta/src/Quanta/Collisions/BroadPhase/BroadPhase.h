#pragma once

#include <Quanta/Diagnostics/Assert.h>

#include <Quanta/Collections/BinaryBVH/BinaryBVH.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/BroadPhase/BroadPhaseProxyIndex.h>
#include <Quanta/Collisions/ColliderPair.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/CollisionMatrix.h>
#include <Quanta/Collisions/CollisionFilter.h>

#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>

#include <Quanta/Profiler/Profiler.h>

#include <vector>
#include <unordered_set>

namespace Quanta
{
	// The proxy that took a removed proxy's index. Its collider must store the new index.
	struct BroadPhaseMovedProxy
	{
		ColliderHandle collider = {};
		BroadPhaseProxyIndex proxy = {};
		bool moved = false;
	};

	// Pairs persist from step to step: only proxies whose stored bounds changed look for new ones,
	// and a pair ends when the stored bounds stop overlapping, a filter rejects it, or both proxies are static.
	class BroadPhase
	{
	private:
		static constexpr int kActiveIndex = 0;
		static constexpr int kStaticIndex = 1;
		static constexpr int kNoTree = 3;	// A collider without a proxy.

		struct ColliderInfo
		{
			ColliderHandle collider;
			OwnerHandle owner;
			uint8_t flags = 0; // Collision layer, trigger, moved (ignore cached pairs).

			ColliderInfo(ColliderHandle col, OwnerHandle owner, int layer, bool isTrigger)
				: collider(col), owner(owner), flags(0)
			{
				SetLayer(layer);
				SetIsTrigger(isTrigger);
				SetIgnoreCachedPairs(true);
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

			bool GetShouldIgnoreCachedPairs() const
			{
				return (bool)(flags & 0b01000000);
			}

			void SetIgnoreCachedPairs(bool ignore)
			{
				if (ignore)
					flags |= 0b01000000;
				else
					flags &= ~0b01000000;
			}
		};

		struct ProxyTree
		{
			Collections::BoundingVolumeHierarchy tree;
			std::vector<ColliderInfo> colliders; // Per leaf
		};

		// Found pairs of one ParallelFor block.
		struct BlockPairs
		{
			std::vector<ColliderPair> rigid;
			std::vector<ColliderPair> soft;
		};

		ProxyTree trees[2]; // Active, static

		std::vector<ColliderPair> rigidPairs;
		std::vector<ColliderPair> softPairs;

		std::vector<BroadPhaseProxyIndex> colliderProxies;	// Per collider handle; tree kNoTree when it has none.
		std::vector<ColliderHandle> removedColliders;		// Since the last GeneratePairs, the colliders we should remove cached pairs of.

		// Scratch, kept to reuse its memory.
		std::vector<int> movedLeaves[2];
		std::vector<BlockPairs> foundPerBlock;
		std::vector<uint8_t> keep;
		std::vector<uint8_t> removedMark;

		static BroadPhaseProxyIndex NoProxy()
		{
			return BroadPhaseProxyIndex(kNoTree, 0);
		}

		void SetColliderProxy(ColliderHandle collider, BroadPhaseProxyIndex proxy)
		{
			if ((int)collider >= (int)colliderProxies.size())
				colliderProxies.resize((int)collider + 1, NoProxy());

			colliderProxies[collider] = proxy;
		}

		BroadPhaseProxyIndex AddProxy(const int treeIndex, const Math::Bounds& bounds, const ColliderHandle collider, OwnerHandle owner, int layer, bool isTrigger, Collections::RefinementOptions refinement, bool ignoreCachedPairs)
		{
			ProxyTree& proxyTree = trees[treeIndex];

			const int leaf = proxyTree.tree.Add(bounds, refinement);
			QT_ASSERT(leaf == (int)proxyTree.colliders.size(), "The tree leaf and the proxy collider arrays are out of step");

			ColliderInfo info(collider, owner, layer, isTrigger);
			info.SetIgnoreCachedPairs(ignoreCachedPairs);
			proxyTree.colliders.push_back(info);

			const BroadPhaseProxyIndex proxy(treeIndex, leaf);
			SetColliderProxy(collider, proxy);
			return proxy;
		}

		// Removes a leaf. The last leaf of its tree takes its index. The collider keeps its pairs.
		BroadPhaseMovedProxy RemoveLeaf(const BroadPhaseProxyIndex index)
		{
			ProxyTree& proxyTree = trees[index.GetTreeIndex()];
			const int leaf = index.GetLeafIndex();
			const int movedFrom = proxyTree.tree.RemoveAtSwapBack(leaf);

			BroadPhaseMovedProxy result;
			if (movedFrom >= 0)
			{
				proxyTree.colliders[leaf] = proxyTree.colliders[movedFrom];
				result = { proxyTree.colliders[leaf].collider, index, true };
				SetColliderProxy(result.collider, index);
			}

			proxyTree.colliders.pop_back();
			return result;
		}

		static bool IsRigid(const ColliderInfo& collider)
		{
			return collider.owner.GetOwnerType() == OwnerType::Rigidbody || collider.owner.GetOwnerType() == OwnerType::None;
		}

		static bool ShouldPair(const ColliderInfo& colA, const ColliderInfo& colB, const CollisionMatrix& collisionMatrix, const CollisionFilter& collisionFilter)
		{
			// Self collision
			if (colA.owner.GetRawValue() == colB.owner.GetRawValue())
				return false;

			// Triggers follow other path for checks
			if (colA.GetIsTrigger() || colB.GetIsTrigger())
				return false;

			// Check collision matrix
			if (!collisionMatrix.ShouldCollide(colA.GetLayer(), colB.GetLayer()))
				return false;

			// Check specific collision pairs
			return collisionFilter.ShouldCollide(colA.collider, colA.owner, colB.collider, colB.owner);
		}

		const ColliderInfo& GetInfo(const BroadPhaseProxyIndex proxy) const
		{
			return trees[proxy.GetTreeIndex()].colliders[proxy.GetLeafIndex()];
		}

		Simd::Bounds4 GetStoredBounds(const BroadPhaseProxyIndex proxy) const
		{
			return trees[proxy.GetTreeIndex()].tree.GetLeafBounds(proxy.GetLeafIndex());
		}

		// Does the pair carry over? Pairs with a moved proxy end here; FindNewPairs finds them again if they still overlap.
		bool PairHolds(const ColliderPair& pair, const CollisionMatrix& collisionMatrix, const CollisionFilter& collisionFilter) const
		{
			const int a = pair.First();
			const int b = pair.Second();

			if (removedMark[a] || removedMark[b])
				return false;

			const BroadPhaseProxyIndex proxyA = colliderProxies[a];
			const BroadPhaseProxyIndex proxyB = colliderProxies[b];

			if (proxyA.GetTreeIndex() == kNoTree || proxyB.GetTreeIndex() == kNoTree)
				return false;

			if (proxyA.GetTreeIndex() == kStaticIndex && proxyB.GetTreeIndex() == kStaticIndex)
				return false;

			const ColliderInfo& infoA = GetInfo(proxyA);
			const ColliderInfo& infoB = GetInfo(proxyB);
			if (infoA.GetShouldIgnoreCachedPairs() || infoB.GetShouldIgnoreCachedPairs())
				return false;

			// Neither moved, so their stored bounds still overlap.
			return ShouldPair(infoA, infoB, collisionMatrix, collisionFilter);
		}

		void RemoveEndedPairs(std::vector<ColliderPair>& pairs, const CollisionMatrix& collisionMatrix, const CollisionFilter& collisionFilter, Collections::ThreadPool& threadPool)
		{
			const int count = (int)pairs.size();
			keep.resize(count);

			Utilities::ParallelFor(threadPool, count, 256, [&](int start, int end, int, int)
				{
					for (int i = start; i < end; i++)
						keep[i] = PairHolds(pairs[i], collisionMatrix, collisionFilter) ? 1 : 0;
				});

			int kept = 0;
			for (int i = 0; i < count; i++)
			{
				if (keep[i])
					pairs[kept++] = pairs[i];
			}

			pairs.resize(kept);
		}

		void FindNewPairs(const CollisionMatrix& collisionMatrix, const CollisionFilter& collisionFilter, Collections::ThreadPool& threadPool)
		{
			const ProxyTree& active = trees[kActiveIndex];
			const ProxyTree& statics = trees[kStaticIndex];

			const int activeCount = (int)movedLeaves[kActiveIndex].size();
			const int totalCount = activeCount + (int)movedLeaves[kStaticIndex].size();

			foundPerBlock.resize(Utilities::kBlocksPerWorker * threadPool.GetWorkerCount());
			for (BlockPairs& found : foundPerBlock)
			{
				found.rigid.clear();
				found.soft.clear();
			}

			// Every pair with a moved proxy is reported once: by the lower of two moved active leaves,
			// by the moved one of a moved and an unmoved, and by the static one of a moved static and an active.
			Utilities::ParallelFor(threadPool, totalCount, 16, [&](int start, int end, int, int block)
				{
					BlockPairs& found = foundPerBlock[block];

					auto report = [&](const ColliderInfo& colA, const ColliderInfo& colB)
						{
							if (ShouldPair(colA, colB, collisionMatrix, collisionFilter))
								(IsRigid(colA) && IsRigid(colB) ? found.rigid : found.soft).push_back(ColliderPair(colA.collider, colB.collider));
						};

					for (int i = start; i < end; i++)
					{
						if (i < activeCount)
						{
							const int leaf = movedLeaves[kActiveIndex][i];
							const ColliderInfo& info = active.colliders[leaf];
							const Simd::Bounds4 bounds = active.tree.GetLeafBounds(leaf);

							active.tree.Query(bounds, [&](int other)
								{
									if (other == leaf || (active.colliders[other].GetShouldIgnoreCachedPairs() && other < leaf))
										return true;

									report(info, active.colliders[other]);
									return true;
								});

							statics.tree.Query(bounds, [&](int other)
								{
									if (!statics.colliders[other].GetShouldIgnoreCachedPairs())
										report(info, statics.colliders[other]);
									return true;
								});
						}
						else
						{
							const int leaf = movedLeaves[kStaticIndex][i - activeCount];
							const ColliderInfo& info = statics.colliders[leaf];

							active.tree.Query(statics.tree.GetLeafBounds(leaf), [&](int other)
								{
									report(info, active.colliders[other]);
									return true;
								});
						}
					}
				});

			// In block order: the same pairs come out in the same order on every run.
			// TODO: Copy the blocks in parallel (offsets from a prefix sum) if we detect the merge in the profiler.
			for (const BlockPairs& found : foundPerBlock)
			{
				rigidPairs.insert(rigidPairs.end(), found.rigid.begin(), found.rigid.end());
				softPairs.insert(softPairs.end(), found.soft.begin(), found.soft.end());
			}
		}

	public:
		// TODO: Build the static tree in one go (Build) instead of adding one by one if we detect long scene load times.
		BroadPhaseProxyIndex AddActiveProxy(const Math::Bounds& bounds, const ColliderHandle collider, OwnerHandle owner, int layer, bool isTrigger, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			return AddProxy(kActiveIndex, bounds, collider, owner, layer, isTrigger, refinement, true);
		}

		BroadPhaseProxyIndex AddStaticProxy(const Math::Bounds& bounds, const ColliderHandle collider, OwnerHandle owner, int layer, bool isTrigger, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			return AddProxy(kStaticIndex, bounds, collider, owner, layer, isTrigger, refinement, true);
		}

		// Moves a proxy from active tree to static. Returns the new proxy index. 'outMovedProxy' is the proxy that took the moved proxy's initial slot.
		BroadPhaseProxyIndex MoveToStatic(const BroadPhaseProxyIndex index, BroadPhaseMovedProxy& outMovedProxy, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			// TODO: If we ever encounter large performance spikes, during sleeping, we should do a batched tree add and update

			if (index.GetTreeIndex() == kStaticIndex)
				return index;

			const ColliderInfo collInfo = trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()];
			const Math::Bounds bounds = GetBounds(index);

			outMovedProxy = RemoveLeaf(index);

			// Its pairs with static proxies end. Its pairs with active ones exist already, unless its bounds changed since the last GeneratePairs.
			return AddProxy(kStaticIndex, bounds, collInfo.collider, collInfo.owner, collInfo.GetLayer(), collInfo.GetIsTrigger(), refinement, collInfo.GetShouldIgnoreCachedPairs());
		}

		// Moves a proxy from static tree to active. Returns the new proxy index. 'outMovedProxy' is the proxy that took the moved proxy's initial slot.
		BroadPhaseProxyIndex MoveToActive(const BroadPhaseProxyIndex index, BroadPhaseMovedProxy& outMovedProxy, Collections::RefinementOptions refinement = Collections::RefinementOptions::BottomUp)
		{
			// TODO: If we ever encounter large performance spikes, during awaking, we should do a batched tree add and update

			if (index.GetTreeIndex() == kActiveIndex)
				return index;

			const ColliderInfo colInfo = trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()];
			const Math::Bounds bounds = GetBounds(index);

			outMovedProxy = RemoveLeaf(index);

			// Its pairs with static proxies ended while it slept, so they're found again.
			return AddProxy(kActiveIndex, bounds, colInfo.collider, colInfo.owner, colInfo.GetLayer(), colInfo.GetIsTrigger(), refinement, true);
		}

		// Removes a proxy (ends persisting pairs of this proxy too). The last proxy of its tree takes its index.
		BroadPhaseMovedProxy RemoveProxy(const BroadPhaseProxyIndex index)
		{
			const ColliderHandle collider = trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()].collider;

			const BroadPhaseMovedProxy result = RemoveLeaf(index);
			colliderProxies[collider] = NoProxy();
			removedColliders.push_back(collider);
			return result;
		}

		// Gets if the enlarged bounds of a proxy still fit the exact bounds of it.
		bool NeedsMove(const BroadPhaseProxyIndex index, const Math::Bounds& bounds, const float margin, Simd::Bounds4& outEnlarged) const
		{
			using namespace Simd;

			const Bounds4 tight = Bounds4::FromBounds(bounds);
			const Bounds4 stored = trees[index.GetTreeIndex()].tree.GetLeafBounds(index.GetLeafIndex());

			Bounds4 largest = tight;
			largest.Expand(4.0f * margin);

			if (stored.Contains(tight) && largest.Contains(stored))
				return false;

			outEnlarged = tight;
			outEnlarged.Expand(margin);
			return true;
		}

		// Updates the tree with the new enlarged bounds of a proxy.
		void MoveProxy(const BroadPhaseProxyIndex index, const Simd::Bounds4& enlarged)
		{
			ProxyTree& proxyTree = trees[index.GetTreeIndex()];
			proxyTree.tree.MoveLeaf(index.GetLeafIndex(), enlarged);
			proxyTree.colliders[index.GetLeafIndex()].SetIgnoreCachedPairs(true);
		}

		// Keeps a proxy's stored bounds around 'bounds', grown by 'margin'. The tree only changes when the collider
		// leaves its stored bounds, or they are much larger than needed.
		void UpdateProxy(const BroadPhaseProxyIndex index, const Math::Bounds& bounds, const float margin)
		{
			Simd::Bounds4 enlarged;
			if (NeedsMove(index, bounds, margin, enlarged))
				MoveProxy(index, enlarged);
		}

		// The proxy looks for pairs again next step, without moving: for when the filter allows more for it.
		void SetIgnoreCachedPairs(const BroadPhaseProxyIndex index)
		{
			trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()].SetIgnoreCachedPairs(true);
		}

		// Updates the info of the collider in the given proxy index.
		void UpdateColliderInfo(const BroadPhaseProxyIndex index, const OwnerHandle owner, const int layer, bool isTrigger)
		{
			ColliderInfo& colInfo = trees[index.GetTreeIndex()].colliders[index.GetLeafIndex()];
			colInfo.owner = owner;
			colInfo.SetLayer(layer);
			colInfo.SetIsTrigger(isTrigger);
			colInfo.SetIgnoreCachedPairs(true);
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

		// Updates the pairs:
		// rigidPairs -> Rigid-Rigid
		// softPairs  -> Rigid-Soft & Soft-Soft
		void GeneratePairs(const CollisionMatrix& collisionMatrix, const CollisionFilter& collisionFilter, Collections::ThreadPool& threadPool)
		{
			ProxyTree& active = trees[kActiveIndex];
			ProxyTree& statics = trees[kStaticIndex];

			{
				QT_PROFILE_SCOPE("Rebuild Trees");

				active.tree.RebuildMoved(threadPool);
				statics.tree.RebuildMoved(threadPool);
			}

			{
				QT_PROFILE_SCOPE("Remove Ended Pairs");

				// End the pairs that no longer hold.
				removedMark.assign(colliderProxies.size(), 0);
				for (const ColliderHandle collider : removedColliders)
					removedMark[collider] = 1;

				RemoveEndedPairs(rigidPairs, collisionMatrix, collisionFilter, threadPool);
				RemoveEndedPairs(softPairs, collisionMatrix, collisionFilter, threadPool);
				removedColliders.clear();
			}

			{
				QT_PROFILE_SCOPE("Find Pairs");

				// Find the new pairs of the moved proxies.
				for (int t = 0; t < 2; t++)
				{
					movedLeaves[t].clear();
					const std::vector<ColliderInfo>& infos = trees[t].colliders;
					for (int leaf = 0; leaf < (int)infos.size(); leaf++)
					{
						if (infos[leaf].GetShouldIgnoreCachedPairs())
							movedLeaves[t].push_back(leaf);
					}
				}

				FindNewPairs(collisionMatrix, collisionFilter, threadPool);
			}

			for (int t = 0; t < 2; t++)
			{
				for (const int leaf : movedLeaves[t])
					trees[t].colliders[leaf].SetIgnoreCachedPairs(false);
			}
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

		// Visits every collider whose proxy the box touches while moving along 'direction' (unit) for 'distance', roughly
		// nearest first. visit(collider, maxDistance) may shorten maxDistance, and returns false to stop.
		template <typename Visit>
		void SweepBox(const Math::Bounds& box, const Math::Vector3& direction, float distance, Visit&& visit) const
		{
			float maxDistance = distance;
			bool stopped = false;

			for (const ProxyTree& proxyTree : trees)
			{
				proxyTree.tree.SweepBox(box, direction, maxDistance, [&](int leaf, float& maxT)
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
				QT_ASSERT((int)proxyTree.colliders.size() == proxyTree.tree.LeafCount(), "The proxy colliders don't match the tree leaves");
			}
		}

		void Clear()
		{
			rigidPairs.clear();
			softPairs.clear();
			colliderProxies.clear();
			removedColliders.clear();

			for (ProxyTree& proxyTree : trees)
			{
				proxyTree.tree.Clear();
				proxyTree.colliders.clear();
			}
		}
	};
}