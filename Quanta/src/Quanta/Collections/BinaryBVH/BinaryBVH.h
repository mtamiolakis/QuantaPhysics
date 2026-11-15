#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Simd/Bounds4.h>

#include <Quanta/Collections/BinaryBVH/Node.h>
#include <Quanta/Collections/BinaryBVH/NodeChild.h>
#include <Quanta/Collections/BinaryBVH/Leaf.h>
#include <Quanta/Collections/BinaryBVH/RefinementOptions.h>
#include <Quanta/Collections/BinaryBVH/BinnedBuilder.h>
#include <Quanta/Collections/BinaryBVH/TraversalStack.h>

#include <vector>
#include <algorithm>
#include <numeric>
#include <cassert>
#include <cmath>
#include <type_traits>

// Partly inspired from bepuphysics v2(https://github.com/bepu/bepuphysics2) and Box3D (https://github.com/erincatto/box3d)


namespace Quanta::Collections
{
	/// <summary>
	/// A binary bounding volume hierarchy (BVH) for fast spatial queries. Leaves are plain indices.
	/// With fewer than 2 leaves the root's slots hold the leaves directly (only ChildA for 1 leaf).
	/// Kept up to date with Refit when every leaf moves each step, or with MoveLeaf and RebuildMoved when few do.
	/// </summary>
	struct BoundingVolumeHierarchy
	{
    private:
		/// <summary>
		/// The BVH nodes.
		/// </summary>
        std::vector<Node> nodes = {};
        std::vector<NodeMetadata> nodesMetadata = {};
        std::vector<Leaf> leaves = {};

        // Every child node has a higher index than its parent: Refit can then run as a backward loop.
        bool ordered = true;

        // Build scratch.
        BinnedBuilder builder;
        std::vector<NodeChild> buildItems;
        std::vector<int> buildSlots;
        std::vector<uint8_t> slotMarks;

        Node& GetRoot()
        {
            return nodes[0];
        }

        void InitializeRoot()
        {
            nodes.clear();
            nodesMetadata.clear();

            nodes.push_back(Node()); // Ensure the root node does not contain garbage data.
            nodesMetadata.push_back(NodeMetadata());

            ordered = true;
        }

        /// <summary>
        /// Used to determine in which subtree to add a node.
        /// </summary>
        /// <returns>The cost of a bounding box. Used to compare the quality of bounding boxes.</returns>
        static float ComputeBoundsCostMetric(const Simd::Bounds4& bounds)
        {
            return bounds.HalfSurfaceArea();
        }

        /// <summary>
        /// Adds a leaf to the BVH.
        /// </summary>
        /// <param name="nodeIndex">The node index this leaf is child of.</param>
        /// <param name="childIndex">The child index of this leaf.</param>
        /// <returns>The new leaf index.</returns>
        int AddLeaf(int nodeIndex, int childIndex)
        {
            leaves.push_back(Leaf(nodeIndex, childIndex));
            return (int)leaves.size() - 1;
        }

        void TryRotate(int rotationRootNodeIndex)
        {
            using namespace Simd;

            Node& rootNode = nodes[rotationRootNodeIndex];
            float initialCostA = ComputeBoundsCostMetric(rootNode.ChildA.GetBounds());
            float initialCostB = ComputeBoundsCostMetric(rootNode.ChildB.GetBounds());

            float leftRotationCostDelta = 0, rightRotationCostDelta = 0;
            bool rightUsesA = false, leftUsesA = false;

            if (rootNode.ChildA.IsNode())
            {
                // Find right rotation cost
                Node& leftNode = nodes[rootNode.ChildA.GetNodeIndex()];

                const Bounds4 rootChildBBounds = rootNode.ChildB.GetBounds();
                const Bounds4 childABounds = leftNode.ChildA.GetBounds();
                const Bounds4 childBBounds = leftNode.ChildB.GetBounds();
                const Bounds4 aaB = Bounds4::Combine(childABounds, rootChildBBounds);
                const Bounds4 abB = Bounds4::Combine(childBBounds, rootChildBBounds);
                float costAAB = ComputeBoundsCostMetric(aaB);
                float costABB = ComputeBoundsCostMetric(abB);
                rightUsesA = costAAB < costABB;
                rightRotationCostDelta = std::min(costAAB, costABB) - initialCostA;
            }

            if (rootNode.ChildB.IsNode())
            {
                // Find left rotation cost
                Node& rightNode = nodes[rootNode.ChildB.GetNodeIndex()];

                const Bounds4 rootChildABounds = rootNode.ChildA.GetBounds();
                const Bounds4 childABounds = rightNode.ChildA.GetBounds();
                const Bounds4 childBBounds = rightNode.ChildB.GetBounds();
                const Bounds4 baB = Bounds4::Combine(rootChildABounds, childABounds);
                const Bounds4 bbB = Bounds4::Combine(rootChildABounds, childBBounds);

                float costBAB = ComputeBoundsCostMetric(baB);
                float costBBB = ComputeBoundsCostMetric(bbB);
                leftUsesA = costBAB < costBBB;
                leftRotationCostDelta = std::min(costBAB, costBBB) - initialCostB;
            }

            // Choose the rotation with the most decrease in cost.
            if (leftRotationCostDelta < 0 || rightRotationCostDelta < 0)
            {
                // Rotations can break the node ordering.
                ordered = false;

                if (leftRotationCostDelta < rightRotationCostDelta)
                {
                    // Perform left rotation.
                    int nodeIndexToReplace = rootNode.ChildB.GetNodeIndex();
                    Node& nodeToReplace = nodes[nodeIndexToReplace];
                    NodeChild childToShiftUp = leftUsesA ? nodeToReplace.ChildB : nodeToReplace.ChildA;
                    NodeChild childToShiftLeft = leftUsesA ? nodeToReplace.ChildA : nodeToReplace.ChildB;
                    nodeToReplace.ChildA = rootNode.ChildA;
                    nodeToReplace.ChildB = childToShiftLeft;
                    Bounds4 mergedBounds = Bounds4::Combine(nodeToReplace.ChildA.GetBounds(), nodeToReplace.ChildB.GetBounds());
                    rootNode.ChildA.SetBounds(mergedBounds);
                    rootNode.ChildA.SetNodeIndex(nodeIndexToReplace);
                    rootNode.ChildA.leafCount = nodeToReplace.ChildA.leafCount + nodeToReplace.ChildB.leafCount;
                    rootNode.ChildB = childToShiftUp;

                    // The replaced node moved from the root's B slot to its A slot.
                    nodesMetadata[nodeIndexToReplace].SetParent(rotationRootNodeIndex, 0);

                    // Update leaf indices if necessary.
                    if (childToShiftUp.IsLeaf())
                    {
                        leaves[childToShiftUp.GetLeafIndex()] = Leaf(rotationRootNodeIndex, 1);
                    }
                    else
                    {
                        nodesMetadata[childToShiftUp.GetNodeIndex()].SetParent(rotationRootNodeIndex, 1);
                    }

                    if (nodeToReplace.ChildA.IsLeaf())
                    {
                        leaves[nodeToReplace.ChildA.GetLeafIndex()] = Leaf(nodeIndexToReplace, 0);
                    }
                    else
                    {
                        nodesMetadata[nodeToReplace.ChildA.GetNodeIndex()].SetParent(nodeIndexToReplace, 0);
                    }

                    if (nodeToReplace.ChildB.IsLeaf())
                    {
                        leaves[nodeToReplace.ChildB.GetLeafIndex()] = Leaf(nodeIndexToReplace, 1);
                    }
                    else
                    {
                        nodesMetadata[nodeToReplace.ChildB.GetNodeIndex()].SetParent(nodeIndexToReplace, 1);
                    }

                    // Keep the moved path connected.
                    if (nodesMetadata[rotationRootNodeIndex].IsMoved())
                        nodesMetadata[nodeIndexToReplace].SetMoved();
                }
                else
                {
                    // Perform right rotation.
                    int nodeIndexToReplace = rootNode.ChildA.GetNodeIndex();
                    Node& nodeToReplace = nodes[nodeIndexToReplace];
                    NodeChild childToShiftUp = rightUsesA ? nodeToReplace.ChildB : nodeToReplace.ChildA;
                    NodeChild childToShiftRight = rightUsesA ? nodeToReplace.ChildA : nodeToReplace.ChildB;
                    nodeToReplace.ChildA = childToShiftRight;
                    nodeToReplace.ChildB = rootNode.ChildB;
                    Bounds4 mergedBounds = Bounds4::Combine(nodeToReplace.ChildA.GetBounds(), nodeToReplace.ChildB.GetBounds());
                    rootNode.ChildB.SetBounds(mergedBounds);
                    rootNode.ChildB.SetNodeIndex(nodeIndexToReplace);
                    rootNode.ChildB.leafCount = nodeToReplace.ChildA.leafCount + nodeToReplace.ChildB.leafCount;
                    rootNode.ChildA = childToShiftUp;

                    // The replaced node moved from the root's A slot to its B slot.
                    nodesMetadata[nodeIndexToReplace].SetParent(rotationRootNodeIndex, 1);

                    // Update leaf indices if necessary.
                    if (childToShiftUp.IsLeaf())
                    {
                        leaves[childToShiftUp.GetLeafIndex()] = Leaf(rotationRootNodeIndex, 0);
                    }
                    else
                    {
                        nodesMetadata[childToShiftUp.GetNodeIndex()].SetParent(rotationRootNodeIndex, 0);
                    }

                    if (nodeToReplace.ChildA.IsLeaf())
                    {
                        leaves[nodeToReplace.ChildA.GetLeafIndex()] = Leaf(nodeIndexToReplace, 0);
                    }
                    else
                    {
                        nodesMetadata[nodeToReplace.ChildA.GetNodeIndex()].SetParent(nodeIndexToReplace, 0);
                    }

                    if (nodeToReplace.ChildB.IsLeaf())
                    {
                        leaves[nodeToReplace.ChildB.GetLeafIndex()] = Leaf(nodeIndexToReplace, 1);
                    }
                    else
                    {
                        nodesMetadata[nodeToReplace.ChildB.GetNodeIndex()].SetParent(nodeIndexToReplace, 1);
                    }

                    // Keep the moved path connected.
                    if (nodesMetadata[rotationRootNodeIndex].IsMoved())
                        nodesMetadata[nodeIndexToReplace].SetMoved();
                }
            }
        }

        /// <summary>
        /// Goes up the tree to refit the bounding boxes and decrement the leaf count.
        /// </summary>
        /// <param name="nodeIndex">The node index to start from.</param>
        void RefitAndUpdateLeafCount(int nodeIndex)
        {
            while (nodesMetadata[nodeIndex].IsSet())
            {
                const NodeMetadata meta = nodesMetadata[nodeIndex];
                const Node& node = nodes[nodeIndex];

                NodeChild& childInParent = nodes[meta.GetParentNodeIndex()].GetChild(meta.GetChildIndexInParent());
                childInParent.SetBounds(Simd::Bounds4::Combine(node.ChildA.GetBounds(), node.ChildB.GetBounds()));
                childInParent.leafCount--;

                nodeIndex = meta.GetParentNodeIndex();
            }
        }

        /// <summary>
        /// Removes the node at index <paramref name="nodeIndex"/>.
        /// If the node to be removed is not at the end of the nodes array, the last node will be moved to the current index.
        /// </summary>
        /// <param name="nodeIndex">The index of the node to remove.</param>
        void RemoveNode(int nodeIndex)
        {
            if (nodeIndex < (int)nodes.size() - 1)
            {
                ordered = false;

                Node& node = nodes[nodeIndex];
                node = nodes[nodes.size() - 1];

                NodeMetadata& metaNode = nodesMetadata[nodeIndex];
                metaNode = nodesMetadata[nodes.size() - 1];

                nodes[metaNode.GetParentNodeIndex()].GetChild(metaNode.GetChildIndexInParent()).SetNodeIndex(nodeIndex);

                for (int i = 0; i < 2; i++)
                {
                    NodeChild& child = node.GetChild(i);
                    if (child.IsNode())
                    {
                        nodesMetadata[child.index].SetParent(nodeIndex, i);
                    }
                    else
                    {
                        leaves[child.GetLeafIndex()] = Leaf(nodeIndex, i);
                    }
                }
            }

            nodes.pop_back();
            nodesMetadata.pop_back();
        }

        // Builds the whole tree from buildItems, which must hold every leaf.
        void BuildFromItems()
        {
            const int count = (int)buildItems.size();

            nodes.assign(std::max(1, count - 1), Node());
            nodesMetadata.assign(nodes.size(), NodeMetadata());

            if (count == 1)
            {
                nodes[0].ChildA = buildItems[0];
                leaves[buildItems[0].GetLeafIndex()] = Leaf(0, 0);
            }
            else if (count >= 2)
            {
                buildSlots.resize(count - 1);
                std::iota(buildSlots.begin(), buildSlots.end(), 0);
                builder.Build(buildItems, buildSlots, nodes, nodesMetadata, leaves);
            }

            ordered = true;
        }

        // Calls f and returns whether to continue: f may return bool (false stops) or nothing.
        template <typename F, typename... Args>
        static bool InvokeContinue(F& f, Args&&... args)
        {
            if constexpr (std::is_same_v<std::invoke_result_t<F&, Args...>, bool>)
            {
                return f(std::forward<Args>(args)...);
            }
            else
            {
                f(std::forward<Args>(args)...);
                return true;
            }
        }

        // Recursive refit for trees that aren't ordered. Returns the subtree's bounds.
        template <typename F>
        Simd::Bounds4 RefitDown(int nodeIndex, F& leafBounds)
        {
            Node& node = nodes[nodeIndex];

            for (int i = 0; i < 2; i++)
            {
                NodeChild& child = node.GetChild(i);
                if (child.IsNode())
                    child.SetBounds(RefitDown(child.GetNodeIndex(), leafBounds));
                else
                    leafBounds(child.GetLeafIndex(), child.min, child.max);
            }

            return Simd::Bounds4::Combine(node.ChildA.GetBounds(), node.ChildB.GetBounds());
        }

        // A ray, or a box swept along a ray (expansion = the box's half extents).
        struct TreeRay
        {
            Simd::Float4 origin;
            Simd::Float4 inverseDirection;
            Simd::Float4 expansion;
        };

        static TreeRay CreateRay(const Math::Vector3& origin, const Math::Vector3& direction, const Math::Vector3& expansion)
        {
            // No zero components, so the inverse stays finite.
            Math::Vector3 inverse;
            for (int i = 0; i < 3; i++)
            {
                const float d = direction[i];
                inverse[i] = 1.0f / (std::abs(d) < 1e-20f ? (d < 0.0f ? -1e-20f : 1e-20f) : d);
            }

            return { Simd::Load(origin), Simd::Load(inverse), Simd::Load(expansion) };
        }

        // Whether the ray enters the child's bounds within [0, maxT], and where.
        static bool Intersects(const TreeRay& ray, const NodeChild& child, float maxT, float& entry)
        {
            using namespace Simd;

            const Bounds4 bounds = child.GetBounds();
            const Float4 t1 = (bounds.min - ray.expansion - ray.origin) * ray.inverseDirection;
            const Float4 t2 = (bounds.max + ray.expansion - ray.origin) * ray.inverseDirection;
            const Float4 tNear = Min(t1, t2);
            const Float4 tFar = Max(t1, t2);

            entry = std::max(std::max(GetX(tNear), GetLane<1>(tNear)), std::max(GetLane<2>(tNear), 0.0f));
            const float exit = std::min(std::min(GetX(tFar), GetLane<1>(tFar)), std::min(GetLane<2>(tFar), maxT));

            return entry <= exit;
        }

        // Ray or box cast, nearer child first. onLeaf(leafIndex, maxT) may shrink maxT.
        template <typename F>
        void Cast(const TreeRay& ray, float maxT, F& onLeaf) const
        {
            const int count = LeafCount();
            if (count == 0)
                return;

            float entryA, entryB;

            if (count == 1)
            {
                if (Intersects(ray, nodes[0].ChildA, maxT, entryA))
                    InvokeContinue(onLeaf, nodes[0].ChildA.GetLeafIndex(), maxT);
                return;
            }

            TraversalStack stack;
            int nodeIndex = 0;

            while (true)
            {
                const Node& node = nodes[nodeIndex];
                const bool hitA = Intersects(ray, node.ChildA, maxT, entryA);
                const bool hitB = Intersects(ray, node.ChildB, maxT, entryB);

                // Visit the nearer hit first.
                const bool aFirst = !hitB || (hitA && entryA <= entryB);
                const NodeChild& first = aFirst ? node.ChildA : node.ChildB;
                const NodeChild& second = aFirst ? node.ChildB : node.ChildA;
                const bool hitFirst = aFirst ? hitA : hitB;
                const bool hitSecond = aFirst ? hitB : hitA;
                const float entrySecond = aFirst ? entryB : entryA;

                // The second child is pushed first, so the first is visited next.
                if (hitSecond && second.IsNode())
                    stack.Push(second.GetNodeIndex());

                if (hitFirst)
                {
                    if (first.IsNode())
                        stack.Push(first.GetNodeIndex());
                    else if (!InvokeContinue(onLeaf, first.GetLeafIndex(), maxT))
                        return;
                }

                // The first leaf may have shrunk maxT.
                if (hitSecond && second.IsLeaf() && entrySecond <= maxT)
                {
                    if (!InvokeContinue(onLeaf, second.GetLeafIndex(), maxT))
                        return;
                }

                if (stack.IsEmpty())
                    return;

                nodeIndex = stack.Pop();
            }
        }

        // Reports the overlapping leaf pairs between two disjoint subtrees, possibly of different trees. Leaves of a come first.
        template <typename F>
        static void FindOverlapsBetween(const BoundingVolumeHierarchy& treeA, const NodeChild& a,
                                        const BoundingVolumeHierarchy& treeB, const NodeChild& b, F& onPair)
        {
            if (a.IsLeaf() && b.IsLeaf())
            {
                onPair(a.GetLeafIndex(), b.GetLeafIndex());
                return;
            }

            // Descend the side that is a node, or the larger one when both are.
            if (b.IsLeaf() || (a.IsNode() && a.leafCount >= b.leafCount))
            {
                const Node& node = treeA.nodes[a.GetNodeIndex()];
                const Simd::Bounds4 boundsB = b.GetBounds();

                if (node.ChildA.GetBounds().Overlaps(boundsB))
                    FindOverlapsBetween(treeA, node.ChildA, treeB, b, onPair);
                if (node.ChildB.GetBounds().Overlaps(boundsB))
                    FindOverlapsBetween(treeA, node.ChildB, treeB, b, onPair);
            }
            else
            {
                const Node& node = treeB.nodes[b.GetNodeIndex()];
                const Simd::Bounds4 boundsA = a.GetBounds();

                if (boundsA.Overlaps(node.ChildA.GetBounds()))
                    FindOverlapsBetween(treeA, a, treeB, node.ChildA, onPair);
                if (boundsA.Overlaps(node.ChildB.GetBounds()))
                    FindOverlapsBetween(treeA, a, treeB, node.ChildB, onPair);
            }
        }

        // Pairs inside each child, then pairs across the two children.
        template <typename F>
        void FindSelfOverlapsInNode(int nodeIndex, F& onPair) const
        {
            const Node& node = nodes[nodeIndex];

            if (node.ChildA.IsNode())
                FindSelfOverlapsInNode(node.ChildA.GetNodeIndex(), onPair);
            if (node.ChildB.IsNode())
                FindSelfOverlapsInNode(node.ChildB.GetNodeIndex(), onPair);

            if (node.ChildA.GetBounds().Overlaps(node.ChildB.GetBounds()))
                FindOverlapsBetween(*this, node.ChildA, *this, node.ChildB, onPair);
        }

    public:
        BoundingVolumeHierarchy()
            : BoundingVolumeHierarchy(0)
        {
        }

        /// <summary>
        /// Initializes a new instance of the <see cref="BoundingVolumeHierarchy"/> struct.
        /// </summary>
        /// <param name="initialLeafCapacity">The initial capacity allocated for leaves.</param>
        BoundingVolumeHierarchy(int initialLeafCapacity)
        {
            nodes.reserve(initialLeafCapacity);
            nodesMetadata.reserve(initialLeafCapacity);
            leaves.reserve(initialLeafCapacity);
            InitializeRoot();
        }

        /// <summary>
        /// Gets the number of items(leaves) of the BVH.
        /// </summary>
        /// <returns>The number of items(leaves) of the BVH.</returns>
        int LeafCount() const
        {
            return (int)leaves.size();
        }

        /// <summary>
        /// The bounds of the whole tree. Empty (inverted) bounds when the tree has no leaves.
        /// </summary>
        Simd::Bounds4 GetBounds() const
        {
            const int count = LeafCount();
            if (count == 0)
                return Simd::Bounds4::Empty();
            if (count == 1)
                return nodes[0].ChildA.GetBounds();

            return Simd::Bounds4::Combine(nodes[0].ChildA.GetBounds(), nodes[0].ChildB.GetBounds());
        }

        /// <summary>
        /// The bounds of a leaf, as stored in the tree.
        /// </summary>
        Simd::Bounds4 GetLeafBounds(int leafIndex) const
        {
            const Leaf leaf = leaves[leafIndex];
            return nodes[leaf.GetParentNodeIndex()].GetChild(leaf.GetChildIndexInParent()).GetBounds();
        }

        /// <summary>
        /// Calls f(leafIndex, bounds) for every leaf.
        /// </summary>
        template <typename F>
        void ForEachLeafBounds(F&& f) const
        {
            for (int i = 0; i < LeafCount(); i++)
                f(i, GetLeafBounds(i));
        }

        /// <summary>
        /// Calls f(bounds, depth) for every internal node below the root. The root's bounds are GetBounds().
        /// </summary>
        template <typename F>
        void ForEachNodeBounds(F&& f) const
        {
            if (LeafCount() < 3)
                return;

            std::vector<std::pair<int, int>> stack = { { 0, 0 } };
            while (!stack.empty())
            {
                const auto [nodeIndex, depth] = stack.back();
                stack.pop_back();

                for (int i = 0; i < 2; i++)
                {
                    const NodeChild& child = nodes[nodeIndex].GetChild(i);
                    if (!child.IsNode())
                        continue;

                    f(child.GetBounds(), depth + 1);
                    stack.push_back({ child.GetNodeIndex(), depth + 1 });
                }
            }
        }

        /// <summary>
        /// The tree's SAH cost: the sum of the internal nodes' half surface areas.
        /// Rebuild when it grows well past its value right after a build.
        /// </summary>
        float ComputeCost() const
        {
            if (LeafCount() < 2)
                return 0.0f;

            float cost = GetBounds().HalfSurfaceArea();
            if (LeafCount() == 2)
                return cost;

            for (const Node& node : nodes)
            {
                if (node.ChildA.IsNode()) cost += node.ChildA.GetBounds().HalfSurfaceArea();
                if (node.ChildB.IsNode()) cost += node.ChildB.GetBounds().HalfSurfaceArea();
            }

            return cost;
        }

        // ----- Building -----

        /// <summary>
        /// Builds the whole tree over 'count' leaves. getLeafBounds(i) returns leaf i's Simd::Bounds4.
        /// </summary>
        template <typename F>
        void Build(int count, F&& getLeafBounds)
        {
            leaves.resize(count);
            buildItems.resize(count);

            for (int i = 0; i < count; i++)
            {
                NodeChild item = {};
                item.SetBounds(getLeafBounds(i));
                item.SetLeafIndex(i);
                item.leafCount = 1;
                buildItems[i] = item;
            }

            BuildFromItems();
        }

        /// <summary>
        /// Builds the whole tree over the given leaf bounds (leaf i = leafBounds[i]).
        /// </summary>
        void Build(const Simd::Bounds4* leafBounds, int count)
        {
            Build(count, [leafBounds](int i) { return leafBounds[i]; });
        }

        /// <summary>
        /// Rebuilds the whole tree from the leaves' current bounds. Leaf indices don't change.
        /// </summary>
        void Rebuild()
        {
            const int count = LeafCount();
            buildItems.resize(count);

            for (int i = 0; i < count; i++)
            {
                const Leaf leaf = leaves[i];
                buildItems[i] = nodes[leaf.GetParentNodeIndex()].GetChild(leaf.GetChildIndexInParent());
            }

            BuildFromItems();
        }

        /// <summary>
        /// Sets a leaf's bounds, grows its ancestors to contain them and marks the path as moved for RebuildMoved.
        /// For the broad phase: call it when a leaf leaves its enlarged bounds.
        /// </summary>
        /// <param name="leafIndex">The leaf.</param>
        /// <param name="enlargedBounds">The new bounds, usually the object's bounds grown by a margin.</param>
        void MoveLeaf(int leafIndex, const Simd::Bounds4& enlargedBounds)
        {
            const Leaf leaf = leaves[leafIndex];
            int nodeIndex = leaf.GetParentNodeIndex();
            nodes[nodeIndex].GetChild(leaf.GetChildIndexInParent()).SetBounds(enlargedBounds);

            while (true)
            {
                NodeMetadata& meta = nodesMetadata[nodeIndex];
                const bool wasMoved = meta.IsMoved();
                meta.SetMoved();

                if (!meta.IsSet())
                    break; // The root.

                NodeChild& slot = nodes[meta.GetParentNodeIndex()].GetChild(meta.GetChildIndexInParent());
                const Simd::Bounds4 slotBounds = slot.GetBounds();
                const bool grew = !slotBounds.Contains(enlargedBounds);

                if (grew)
                    slot.SetBounds(Simd::Bounds4::Combine(slotBounds, enlargedBounds));

                // The ancestors are already marked and contain these bounds.
                if (!grew && wasMoved)
                    break;

                nodeIndex = meta.GetParentNodeIndex();
            }
        }

        /// <summary>
        /// Whether any leaf moved (MoveLeaf) since the last rebuild.
        /// </summary>
        bool HasMovedLeaves() const
        {
            return nodesMetadata[0].IsMoved();
        }

        /// <summary>
        /// Rebuilds the part of the tree above moved leaves, keeping unmoved subtrees whole and reusing the rebuilt nodes' slots.
        /// </summary>
        void RebuildMoved()
        {
            bool onlyLeaves;
            if (!GatherMoved(onlyLeaves))
                return;

            builder.Build(buildItems, buildSlots, nodes, nodesMetadata, leaves);

            // Kept subtrees may now have lower indices than their parents.
            ordered = onlyLeaves;
        }

        /// <summary>
        /// Same as RebuildMoved, with large rebuilds building their subtrees on the pool.
        /// </summary>
        void RebuildMoved(ThreadPool& pool)
        {
            bool onlyLeaves;
            if (!GatherMoved(onlyLeaves))
                return;

            builder.BuildParallel(buildItems, buildSlots, nodes, nodesMetadata, leaves, pool);

            // Kept subtrees may now have lower indices than their parents.
            ordered = onlyLeaves;
        }

    private:
        // Gathers the slots and items of a moved rebuild. False when there is nothing to build.
        bool GatherMoved(bool& onlyLeaves)
        {
            if (!nodesMetadata[0].IsMoved())
                return false;

            if (LeafCount() <= 2)
            {
                // The root's slots are the leaves: nothing to rebuild.
                nodesMetadata[0].Clear();
                return false;
            }

            // Moved nodes give their slots back; their other children become the items to build over.
            buildItems.clear();
            buildSlots.clear();
            onlyLeaves = true;

            TraversalStack stack;
            stack.Push(0);
            while (!stack.IsEmpty())
            {
                const int nodeIndex = stack.Pop();
                buildSlots.push_back(nodeIndex);

                for (int i = 0; i < 2; i++)
                {
                    const NodeChild& child = nodes[nodeIndex].GetChild(i);

                    if (child.IsNode() && nodesMetadata[child.GetNodeIndex()].IsMoved())
                    {
                        stack.Push(child.GetNodeIndex());
                    }
                    else
                    {
                        buildItems.push_back(child);
                        onlyLeaves = onlyLeaves && child.IsLeaf();
                    }
                }
            }

            // Slots in index order keep parents before their children and the root at 0: marked, then gathered, instead of sorted.
            slotMarks.assign(nodes.size(), 0);
            for (const int slot : buildSlots)
                slotMarks[slot] = 1;
            buildSlots.clear();
            for (int i = 0; i < (int)slotMarks.size(); i++)
            {
                if (slotMarks[i])
                    buildSlots.push_back(i);
            }

            nodesMetadata[0].Clear();
            return true;
        }

    public:
        /// <summary>
        /// The split heuristic of Build, Rebuild and RebuildMoved.
        /// </summary>
        void SetBuildHeuristic(BuildHeuristic heuristic)
        {
            builder.heuristic = heuristic;
        }

        // ----- Incremental changes -----

        // TODO: Use branch-and-bound sibling search here, like Box3D, if trees built by Add show slow queries in the profiler.
        /// <summary>
        /// Adds the given bounding box to the tree and returns its leaf index.
        /// </summary>
        /// <param name="bounds">The bounding box to add to the BVH.</param>
        /// <param name="refinement">How to refine the BVH tree after adding.</param>
        /// <returns>The index of the leaf this bounding box will be located in.</returns>
        int Add(Math::Bounds bounds, RefinementOptions refinement = RefinementOptions::NoRefinement)
        {
            using namespace Simd;

            Bounds4 bounds4 = Bounds4::FromBounds(bounds);

            int newLeafIndex = -1;

            // Are we still in the root node?
            if (leaves.size() < 2)
            {
                NodeChild& leafChild = leaves.empty() ? nodes[0].ChildA : nodes[0].ChildB;
                leafChild.SetBounds(bounds4);
                newLeafIndex = AddLeaf(0, (int)leaves.size());
                leafChild.leafCount = 1;
                leafChild.SetLeafIndex(newLeafIndex);
                return newLeafIndex;
            }

            // We need to traverse the tree to find the right place for the new leaf.
            {
                int nodeIndex = 0;
                const int newNodeIndex = (int)nodes.size();
                nodes.push_back(Node()); // Every insertion past the root creates exactly one node.
                nodesMetadata.push_back(NodeMetadata());
                newLeafIndex = AddLeaf(newNodeIndex, 0);

                while (true)
                {
                    if (refinement == RefinementOptions::TopDown)
                    {
                        TryRotate(nodeIndex);
                    }

                    Node& node = nodes[nodeIndex];

                    // Calculate the new subtree bounds if the new item is added to them.
                    Bounds4 combinedA = Bounds4::Combine(bounds4, node.ChildA.GetBounds());
                    Bounds4 combinedB = Bounds4::Combine(bounds4, node.ChildB.GetBounds());

                    // Compute quality decrease.
                    float boundsMetricIncreaseA = ComputeBoundsCostMetric(combinedA) - ComputeBoundsCostMetric(node.ChildA.GetBounds());
                    float boundsMetricIncreaseB = ComputeBoundsCostMetric(combinedB) - ComputeBoundsCostMetric(node.ChildB.GetBounds());

                    // Prefer the child with less increase in our Bounds Metric. If equal prefer the one with less leaves.
                    bool useSubtreeA = boundsMetricIncreaseA == boundsMetricIncreaseB ? (node.ChildA.leafCount < node.ChildB.leafCount) : boundsMetricIncreaseA < boundsMetricIncreaseB;

                    Bounds4& chosenCombinedBounds = useSubtreeA ? combinedA : combinedB;
                    NodeChild& chosenChild = useSubtreeA ? node.ChildA : node.ChildB;

                    if (chosenChild.IsLeaf())
                    {
                        // If the chosen child is a leaf we need to construct a new internal node and add the new bounds there.
                        Node& newNode = nodes[newNodeIndex];
                        NodeMetadata& newNodeMetadata = nodesMetadata[newNodeIndex];

                        newNodeMetadata.SetParent(nodeIndex, useSubtreeA ? 0 : 1);

                        // Add the new bounds as the first child-leaf of the new node.
                        newNode.ChildA.SetBounds(bounds4);
                        newNode.ChildA.leafCount = 1;
                        newNode.ChildA.SetLeafIndex(newLeafIndex);

                        // Add/Move the old node to be a leaf of the new node, and update the old leaf in the leaves list.
                        newNode.ChildB = chosenChild;

                        leaves[chosenChild.GetLeafIndex()] = Leaf(newNodeIndex, 1);

                        // Update the parent reference to point to new node.
                        chosenChild.SetBounds(chosenCombinedBounds);
                        chosenChild.leafCount = 2;
                        chosenChild.SetNodeIndex(newNodeIndex);

                        break;
                    }
                    else
                    {
                        // If the chosen child is a subtree continue the traversal down but increase from now the leaf count.
                        int currChildNodeIndex = chosenChild.GetNodeIndex();
                        int currChildLeafCount = chosenChild.leafCount;
                        chosenChild.SetBounds(chosenCombinedBounds);
                        chosenChild.SetNodeIndex(currChildNodeIndex);
                        chosenChild.leafCount = currChildLeafCount + 1;
                        nodeIndex = currChildNodeIndex;
                    }
                }
            }

            if (refinement == RefinementOptions::BottomUp)
            {
                int nodeIndex = leaves[newLeafIndex].GetParentNodeIndex();

                // Start from the leaf and go up to the root.
                while (true)
                {
                    TryRotate(nodeIndex);

                    // We stop at the root.
                    if (!nodesMetadata[nodeIndex].IsSet())
                    {
                        break;
                    }

                    nodeIndex = nodesMetadata[nodeIndex].GetParentNodeIndex();
                }
            }

            return newLeafIndex;
        }

        /// <summary>
        /// Removes the leaf with the given index.
        /// If the leaf to be removed is not at the end of the leaves array the last leaf will be moved to the removed leaf slot.
        /// </summary>
        /// <param name="leafIndex">The index of the leaf to remove.</param>
        /// <returns>The former index of the leaf that was moved into the removed leaf slot. If the removed leaf was the last one in the list -1 is returned.</returns>
        int RemoveAtSwapBack(int leafIndex)
        {
            assert(leafIndex >= 0 && leafIndex < (int)leaves.size() && "Leaf index out of range");

            Leaf leaf = leaves[leafIndex];

            // Remove the leaf from the leaves list.

            // If it is not the last element swap.
            if (leafIndex < (int)leaves.size() - 1)
            {
                Leaf lastLeaf = leaves[leaves.size()-1];
                leaves[leafIndex] = std::move(leaves[leaves.size()-1]);

                // Fix swapped leaf parent
                Node& parentNode = nodes[lastLeaf.GetParentNodeIndex()];
                NodeChild& parentNodeChild = parentNode.GetChild(lastLeaf.GetChildIndexInParent());
                parentNodeChild.SetLeafIndex(leafIndex);
            }
            leaves.pop_back();


            {
                // Remove the leaf from the parent node.
                Node& node = nodes[leaf.GetParentNodeIndex()];
                NodeMetadata& metaNode = nodesMetadata[leaf.GetParentNodeIndex()];

                int survivorChildIndexInNode = leaf.GetChildIndexInParent() == 0 ? 1 : 0;
                NodeChild& survivorChild = node.GetChild(survivorChildIndexInNode);

                Node& parentNode = nodes[metaNode.GetParentNodeIndex()];

                // Should the node collapse?
                if (metaNode.IsSet())
                {
                    // A non-root node collapses: its other child takes its place in the parent.
                    NodeChild& childInParent = parentNode.GetChild(metaNode.GetChildIndexInParent());
                    childInParent = survivorChild;

                    if (survivorChild.IsLeaf())
                    {
                        // It's a leaf. Update the leaf in the leaves list.
                        leaves[survivorChild.GetLeafIndex()] = Leaf(metaNode.GetParentNodeIndex(), metaNode.GetChildIndexInParent());
                    }
                    else
                    {
                        // It's an internal node. Update the parent node.
                        NodeMetadata& survivorMetaNode = nodesMetadata[survivorChild.GetNodeIndex()];
                        survivorMetaNode.SetParent(metaNode.GetParentNodeIndex(), metaNode.GetChildIndexInParent());
                    }

                    // Go up the tree starting from the parent to refit and decrement leaf count.
                    RefitAndUpdateLeafCount(metaNode.GetParentNodeIndex());

                    // Remove the collapsed node.
                    RemoveNode(leaf.GetParentNodeIndex());
                }
                else
                {
                    // The root doesn't collapse.
                    if (leaves.size() > 0)
                    {
                        // If the surviving child of the root is an internal node, then it should become the new root.
                        if (survivorChild.IsNode())
                        {
                            int pulledNodeIndex = survivorChild.GetNodeIndex();
                            const bool moved = nodesMetadata[0].IsMoved() || nodesMetadata[pulledNodeIndex].IsMoved();

                            nodes[0] = nodes[pulledNodeIndex]; // Move it to the root.
                            nodesMetadata[0].Clear();
                            if (moved)
                                nodesMetadata[0].SetMoved();

                            // Update the children's parents.
                            for (int i = 0; i < 2; i++)
                            {
                                NodeChild& child = nodes[0].GetChild(i);
                                if (child.IsNode())
                                {
                                    nodesMetadata[child.GetNodeIndex()].SetParent(0, i);
                                }
                                else
                                {
                                    leaves[child.GetLeafIndex()] = Leaf(0, i);
                                }
                            }

                            RemoveNode(pulledNodeIndex);
                        }
                        else
                        {
                            // The survivor child is a leaf, ensure it is on the 0 slot.
                            if (survivorChildIndexInNode > 0)
                            {
                                NodeChild& firstChild = node.GetChild(0);
                                firstChild = nodes[0].ChildB;

                                // Update the leaf parent
                                leaves[survivorChild.GetLeafIndex()] = Leaf(0, 0);
                            }
                        }
                    }
                }
            }

            return leafIndex < (int)leaves.size() ? (int)leaves.size() : -1;
        }

        /// <summary>
        /// Updates the bounds of the given leaf.
        /// Does not refit.
        /// </summary>
        /// <param name="leafIndex">The leaf index.</param>
        /// <param name="min">The bounds min.</param>
        /// <param name="max">The bounds max.</param>
        void Update(int leafIndex, const Math::Vector3& min, const Math::Vector3& max)
        {
            const Leaf leaf = leaves[leafIndex];

            NodeChild& child = nodes[leaf.GetParentNodeIndex()].GetChild(leaf.GetChildIndexInParent());

            child.min = min;
            child.max = max;
        }

        /// <summary>
        /// Updates the bounds of the given leaf.
        /// Does not refit.
        /// </summary>
        /// <param name="leafIndex">The leaf index.</param>
        /// <param name="bounds">The bounds.</param>
        void Update(int leafIndex, const Simd::Bounds4& bounds)
        {
            const Leaf leaf = leaves[leafIndex];

            nodes[leaf.GetParentNodeIndex()].GetChild(leaf.GetChildIndexInParent()).SetBounds(bounds);
        }

        // ----- Refitting -----

        /// <summary>
        /// Refits all the way up to the root node, updating all the AABBs.
        /// </summary>
        /// <param name="nodeIndex">The node index to start refitting from.</param>
        void RefitUp(int nodeIndex)
        {
            while (nodesMetadata[nodeIndex].IsSet())
            {
                const NodeMetadata meta = nodesMetadata[nodeIndex];
                const Node& node = nodes[nodeIndex];

                nodes[meta.GetParentNodeIndex()].GetChild(meta.GetChildIndexInParent())
                    .SetBounds(Simd::Bounds4::Combine(node.ChildA.GetBounds(), node.ChildB.GetBounds()));

                nodeIndex = meta.GetParentNodeIndex();
            }
        }

        /// <summary>
        /// Refits all the way up to the root node, updating all the AABBs.
        /// </summary>
        /// <param name="leafIndex">The leaf to start refitting from.</param>
        void RefitUpFromLeaf(int leafIndex)
        {
            RefitUp(leaves[leafIndex].GetParentNodeIndex());
        }

        /// <summary>
        /// Refits the whole tree in one pass, letting leafBounds(leafIndex, min, max) write each leaf's new bounds.
        /// </summary>
        /// <param name="leafBounds">Called as leafBounds(int leafIndex, Math::Vector3&amp; min, Math::Vector3&amp; max).</param>
        template <typename F>
        void Refit(F&& leafBounds)
        {
            const int count = LeafCount();
            if (count == 0)
                return;

            if (count == 1)
            {
                NodeChild& child = nodes[0].ChildA;
                leafBounds(child.GetLeafIndex(), child.min, child.max);
                return;
            }

            if (!ordered)
            {
                RefitDown(0, leafBounds);
                return;
            }

            // Children come after their parents, so each node is complete before its parent reads it.
            for (int nodeIndex = (int)nodes.size() - 1; nodeIndex >= 0; nodeIndex--)
            {
                Node& node = nodes[nodeIndex];

                if (node.ChildA.IsLeaf()) leafBounds(node.ChildA.GetLeafIndex(), node.ChildA.min, node.ChildA.max);
                if (node.ChildB.IsLeaf()) leafBounds(node.ChildB.GetLeafIndex(), node.ChildB.min, node.ChildB.max);

                if (nodeIndex > 0)
                {
                    const NodeMetadata meta = nodesMetadata[nodeIndex];
                    nodes[meta.GetParentNodeIndex()].GetChild(meta.GetChildIndexInParent())
                        .SetBounds(Simd::Bounds4::Combine(node.ChildA.GetBounds(), node.ChildB.GetBounds()));
                }
            }
        }

        /// <summary>
        /// Refits the whole tree from the leaf bounds already stored (after Update calls).
        /// </summary>
        void Refit()
        {
            Refit([](int, Math::Vector3&, Math::Vector3&) {});
        }

        // ----- Queries -----

        /// <summary>
        /// Calls onLeaf(leafIndex) for every leaf whose bounds overlap the given bounds.
        /// onLeaf may return bool: false stops the query.
        /// </summary>
        template <typename F>
        void Query(const Simd::Bounds4& bounds, F&& onLeaf) const
        {
            const int count = LeafCount();
            if (count == 0)
                return;

            if (count == 1)
            {
                if (nodes[0].ChildA.GetBounds().Overlaps(bounds))
                    InvokeContinue(onLeaf, nodes[0].ChildA.GetLeafIndex());
                return;
            }

            TraversalStack stack;
            int nodeIndex = 0;

            while (true)
            {
                const Node& node = nodes[nodeIndex];

                for (int i = 0; i < 2; i++)
                {
                    const NodeChild& child = node.GetChild(i);
                    if (!child.GetBounds().Overlaps(bounds))
                        continue;

                    if (child.IsNode())
                        stack.Push(child.GetNodeIndex());
                    else if (!InvokeContinue(onLeaf, child.GetLeafIndex()))
                        return;
                }

                if (stack.IsEmpty())
                    return;

                nodeIndex = stack.Pop();
            }
        }

        template <typename F>
        void Query(const Math::Bounds& bounds, F&& onLeaf) const
        {
            Query(Simd::Bounds4::FromBounds(bounds), onLeaf);
        }

        /// <summary>
        /// Casts a ray, calling onLeaf(leafIndex, maxT) for every leaf whose bounds it enters within [0, maxT], roughly
        /// nearest first. onLeaf may lower maxT (float&amp;) to prune farther leaves, and may return false to stop.
        /// </summary>
        /// <param name="direction">Need not be normalized: distances are in units of its length.</param>
        template <typename F>
        void Raycast(const Math::Vector3& origin, const Math::Vector3& direction, float maxT, F&& onLeaf) const
        {
            Cast(CreateRay(origin, direction, Math::Vector3::Zero()), maxT, onLeaf);
        }

        /// <summary>
        /// Sweeps a box along a direction, calling onLeaf(leafIndex, maxT) for every leaf whose bounds it touches
        /// within [0, maxT]. The same rules as Raycast.
        /// </summary>
        template <typename F>
        void SweepBox(const Math::Bounds& box, const Math::Vector3& direction, float maxT, F&& onLeaf) const
        {
            Cast(CreateRay(box.Center(), direction, box.HalfExtents()), maxT, onLeaf);
        }

        // TODO: Only visit moved subtrees (Box3D) if we detect large spikes from pair finding in scenes with many resting bodies.
        // TODO: Split the recursion into parallel tasks if pair finding shows large spikes in big scenes.
        /// <summary>
        /// Calls onPair(leafA, leafB) once for every pair of leaves with overlapping bounds.
        /// </summary>
        template <typename F>
        void FindSelfOverlaps(F&& onPair) const
        {
            if (LeafCount() < 2)
                return;

            FindSelfOverlapsInNode(0, onPair);
        }

        /// <summary>
        /// Calls onPair(leafInThis, leafInOther) for every pair of leaves, one from each tree, with overlapping bounds.
        /// </summary>
        template <typename F>
        void FindOverlaps(const BoundingVolumeHierarchy& other, F&& onPair) const
        {
            // The root's used slots cover each whole tree.
            const int countA = std::min(LeafCount(), 2);
            const int countB = std::min(other.LeafCount(), 2);

            for (int i = 0; i < countA; i++)
            {
                const NodeChild& a = nodes[0].GetChild(i);

                for (int j = 0; j < countB; j++)
                {
                    const NodeChild& b = other.nodes[0].GetChild(j);

                    if (a.GetBounds().Overlaps(b.GetBounds()))
                        FindOverlapsBetween(*this, a, other, b, onPair);
                }
            }
        }

        /// <summary>
        /// Clear the BVH and all its internal data.
        /// </summary>
        void Clear()
        {
            leaves.clear();
            InitializeRoot();
        }

        /// <summary>
        /// Asserts every invariant of the tree. Debug builds only.
        /// Pass checkBounds = false between Update and Refit, while node bounds are stale.
        /// </summary>
        /// <param name="checkBounds">Also check that every node's bounds contain its children's.</param>
        void Validate(bool checkBounds = true) const
        {
        #if defined(QT_DEBUG)
            const int leafCount = LeafCount();
            const int nodeCount = (int)nodes.size();

            assert(nodesMetadata.size() == nodes.size() && "Node and metadata arrays differ in size");
            assert(nodeCount == std::max(1, leafCount - 1) && "Wrong node count for the leaf count");
            assert(!nodesMetadata[0].IsSet() && "The root has a parent");

            // Every non-root node and every leaf must be referenced exactly once.
            std::vector<int> nodeReferences(nodeCount, 0);
            std::vector<int> leafReferences(leafCount, 0);

            for (int n = 0; n < nodeCount; n++)
            {
                const Node& node = nodes[n];

                // The root uses one slot per leaf, up to 2; other nodes use both.
                const int childCount = n == 0 ? std::min(leafCount, 2) : 2;

                if (n != 0)
                    assert(nodesMetadata[n].IsSet() && "A non-root node has no parent");

                for (int i = 0; i < childCount; i++)
                {
                    const NodeChild& child = i == 0 ? node.ChildA : node.ChildB;

                    if (child.IsLeaf())
                    {
                        const int leafIndex = child.GetLeafIndex();
                        assert(leafIndex >= 0 && leafIndex < leafCount && "Leaf index out of range");
                        assert(child.leafCount == 1 && "A leaf child must have a leaf count of 1");
                        assert(leaves[leafIndex].GetParentNodeIndex() == n && leaves[leafIndex].GetChildIndexInParent() == i
                            && "Leaf doesn't point back at the slot holding it");

                        leafReferences[leafIndex]++;
                    }
                    else
                    {
                        // Index 0 would be the root, e.g. a zeroed slot.
                        const int childNodeIndex = child.GetNodeIndex();
                        assert(childNodeIndex > 0 && childNodeIndex < nodeCount && "Node index out of range, or points at the root");

                        assert((!ordered || childNodeIndex > n) && "Tree marked ordered has a child before its parent");

                        const NodeMetadata meta = nodesMetadata[childNodeIndex];
                        assert(meta.IsSet() && meta.GetParentNodeIndex() == n && meta.GetChildIndexInParent() == i
                            && "Node metadata doesn't point back at the slot holding it");

                        // A moved node's parent must be moved, or RebuildMoved never reaches it.
                        assert((!meta.IsMoved() || nodesMetadata[n].IsMoved()) && "A moved node under an unmoved parent");

                        const Node& childNode = nodes[childNodeIndex];
                        assert(child.leafCount == childNode.ChildA.leafCount + childNode.ChildB.leafCount
                            && "Leaf count isn't the sum of the children's");

                        // Exact containment: Refit combines with min/max.
                        if (checkBounds)
                        {
                            const Simd::Bounds4 bounds = child.GetBounds();
                            assert(bounds.Contains(childNode.ChildA.GetBounds()) && bounds.Contains(childNode.ChildB.GetBounds())
                                && "Bounds don't contain the children's bounds");
                        }

                        nodeReferences[childNodeIndex]++;
                    }
                }
            }

            for (int n = 1; n < nodeCount; n++)
                assert(nodeReferences[n] == 1 && "A node is referenced by no slot or by several");

            for (int l = 0; l < leafCount; l++)
                assert(leafReferences[l] == 1 && "A leaf is referenced by no slot or by several");

            int rootLeafCount = 0;
            if (leafCount > 0) rootLeafCount += nodes[0].ChildA.leafCount;
            if (leafCount > 1) rootLeafCount += nodes[0].ChildB.leafCount;
            assert(rootLeafCount == leafCount && "The root's leaf counts don't add up to the tree's leaf count");
#else
            (void)checkBounds;
#endif
        }
    };
}
