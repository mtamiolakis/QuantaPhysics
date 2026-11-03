#pragma once

#include <Quanta/Math/Math.h>

#include <Quanta/Collections/BinaryBVH/Node.h>
#include <Quanta/Collections/BinaryBVH/NodeChild.h>
#include <Quanta/Collections/BinaryBVH/Leaf.h>
#include <Quanta/Collections/BinaryBVH/RefinementOptions.h>

#include <vector>

// Partly inspired from bepuphysics v2(https://github.com/bepu/bepuphysics2)  


namespace Quanta::Collections
{
	/// <summary>
	/// A binary bounding volume hierarchy (BVH) for fast spatial queries.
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
        }

        /// <summary>
        /// Used to determine in which subtree to add a node.
        /// </summary>
        /// <returns>The cost of a bounding box. Used to compare the quality of bounding boxes.</returns>
        static float ComputeBoundsCostMetric(const Simd::Bounds4& bounds)
        {
            // For now we use SAH(Surface Area Heuristic) for calculating quality. 
            // Higher return values mean lower quality of the bounds.

            // To avoid extra multiplications, we use half of the surface area of the bounds.
            return bounds.HalfSurfaceArea();
        }

        /// <summary>
        /// Adds a leaf to the BVH.
        /// </summary>
        /// <param name="nodeIndex">The node index this leaf is child of.</param>
        /// <param name="childIndex">The child index of this leaf.</param>
        /// <returns></returns>
        int AddLeaf(int nodeIndex, int childIndex)
        {
            leaves.push_back(Leaf(nodeIndex, childIndex));
            return leaves.size() - 1;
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

    public:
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
            return leaves.size();
        }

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
                newLeafIndex = AddLeaf(0, leaves.size());
                leafChild.leafCount = 1;
                leafChild.SetLeafIndex(newLeafIndex);
                return newLeafIndex;
            }

            // We need to traverse the tree to find the right place for the new leaf.
            {
                // Ensure Node Capacity.
                int nodeIndex = 0;
                const int newNodeIndex = (int)nodes.size();
                nodes.push_back(Node());              // every insertion past the root creates exactly one node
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

                    // Choose the subtree we should go with.
                    // Prefer the child with less increase in our Bounds Metric. If equal prefer the one with less leaves.
                    bool useSubtreeA = boundsMetricIncreaseA == boundsMetricIncreaseB ? (node.ChildA.leafCount < node.ChildB.leafCount) : boundsMetricIncreaseA < boundsMetricIncreaseB;

                    // Calculate final merged boxes
                    Bounds4& chosenCombinedBounds = useSubtreeA ? combinedA : combinedB;
                    NodeChild& chosenChild = useSubtreeA ? node.ChildA : node.ChildB;

                    //UnityEngine.Debug.LogError($"<color=green>ChosenChild</color>{chosenChild}");

                    if (chosenChild.IsLeaf())
                    {
                        // If the chosen child is a leaf we need to construct a new internal node and add the new bounds there.
                        Node& newNode = nodes[newNodeIndex];
                        NodeMetadata& newNodeMetadata = nodesMetadata[newNodeIndex];

                        // Assign the metadata info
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

                        // New bounds inserted break.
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
        /// Updates the bounds of the given leaf.
        /// Does not refit.
        /// </summary>
        /// <param name="leafIndex">The leaf index.</param>
        /// <param name="min">The bounds min.</param>
        /// <param name="max">The bounds max.</param>
        void Update(int leafIndex, const Math::Vector3& min, const Math::Vector3& max)
        {
            Leaf& leaf = leaves[leafIndex];

            Node& parentNode = nodes[leaf.GetParentNodeIndex()];

            NodeChild& child = parentNode.GetChild(leaf.GetChildIndexInParent());

            child.min = min;
            child.max = max;
        }

        /// <summary>
        /// Updates the bounds of the given leaf.
        /// Does not refit.
        /// </summary>
        /// <param name="leafIndex">The leaf index.</param>
        /// <param name="max">The bounds.</param>
        void Update(int leafIndex, const Simd::Bounds4 bounds)
        {
            Leaf& leaf = leaves[leafIndex];

            Node& parentNode = nodes[leaf.GetParentNodeIndex()];

            NodeChild& child = parentNode.GetChild(leaf.GetChildIndexInParent());

            child.SetBounds(bounds);
        }

        /// <summary>
        /// Refits all the way up to the root node, updating all the AABBs.
        /// </summary>
        /// <param name="nodeIndex">The node index to start refitting from.</param>
        void RefitUp(int nodeIndex)
        {
            using namespace Simd;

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
        /// Recursively refit this node and all its children with a depth-first traversal.
        /// </summary>
        /// <param name="nodeIndex">The node index to start refitting from.</param>
        Simd::Bounds4 RefitDown(int nodeIndex)
        {
            Node& node = nodes[nodeIndex];

            if (node.ChildA.IsNode())
                node.ChildA.SetBounds(RefitDown(node.ChildA.GetNodeIndex()));
            if (node.ChildB.IsNode())
                node.ChildB.SetBounds(RefitDown(node.ChildB.GetNodeIndex()));

            return Simd::Bounds4::Combine(node.ChildA.GetBounds(), node.ChildB.GetBounds());
        }

        /// <summary>
        /// Refits the whole tree recursively with a breadth-first manner.
        /// </summary>
        void Refit()
        {
            if (leaves.size() < 2)
                return;   // the root's leaf children are the whole tree: nothing to refit

            RefitDown(0);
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
        /// Removes the node at index <paramref name="nodeIndex"/>.
        /// If the node to be removed is not at the end of the nodes array, the last node will be moved to the current index.
        /// </summary>
        /// <param name="nodeIndex">The index of the node to remove.</param>
        void RemoveNode(int nodeIndex)
        {
            if (nodeIndex < nodes.size() - 1)
            {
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
                        // Child is a node.
                        nodesMetadata[child.index].SetParent(nodeIndex, i);
                    }
                    else
                    {
                        // Child is a leaf.
                        leaves[child.GetLeafIndex()] = Leaf(nodeIndex, i);
                    }
                }
            }

            // Finally resize the list.
            nodes.pop_back();
            nodesMetadata.pop_back();
        }

        /// <summary>
        /// Removes the leaf with the given index.
        /// If the leaf to be removed is not at the end of the leaves array the last leaf will be moved to the removed leaf slot.
        /// </summary>
        /// <param name="leafIndex">The index of the leaf to remove.</param>
        /// <returns>The former index of the leaf that was moved into the removed leaf slot. If the removed leaf was the last one in the list -1 is returned.</returns>
        int RemoveAtSwapBack(int leafIndex)
        {
            assert(leafIndex >= 0 && leafIndex < leaves.size() && "Leaf index out of range of [0,{leafList.Length - 1}].");

            Leaf leaf = leaves[leafIndex];

            // Remove the leaf from the leaves list.

            // If it is not the last element swap.
            if (leafIndex < leaves.size() - 1)
            {
                Leaf lastLeaf = leaves[leaves.size()-1];
                leaves[leafIndex] = std::move(leaves[leaves.size()-1]);

                // Fix swapped leaf parent
                Node& parentNode = nodes[lastLeaf.GetParentNodeIndex()];
                NodeChild& parentNodeChild = parentNode.GetChild(lastLeaf.GetChildIndexInParent());
                parentNodeChild.SetLeafIndex(leafIndex);
            }
            leaves.pop_back();


            // Decrement the leaf count.
            {
                // Remove the leaf from the parent node.
                Node& node = nodes[leaf.GetParentNodeIndex()];
                NodeMetadata& metaNode = nodesMetadata[leaf.GetParentNodeIndex()];
                NodeChild& nodeChild = node.GetChild(leaf.GetChildIndexInParent());

                int survivorChildIndexInNode = leaf.GetChildIndexInParent() == 0 ? 1 : 0;
                NodeChild& survivorChild = node.GetChild(survivorChildIndexInNode);

                Node& parentNode = nodes[metaNode.GetParentNodeIndex()];

                // Should the node collapse?
                if (metaNode.IsSet())
                {
                    // This is a non-root internal node.
                    // Since there are only two children in the node, then the node containing the removed leaf will collapse.

                    // Move the other node into the first slot that used to point to the collapsing internal node.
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
                    // This is the root node. It should not collapse.
                    // If the other child is an internal node then it should become the new root.
                    if (leaves.size() > 0)
                    {
                        // If the surviving child of the root is an internal node, then it should become the new root.
                        if (survivorChild.IsNode())
                        {
                            // The survivor child is an internal node.
                            int pulledNodeIndex = survivorChild.GetNodeIndex();
                            nodes[0] = nodes[pulledNodeIndex]; // Move it to the root.
                            nodesMetadata[0].Clear();

                            // Update the parent.
                            for (int i = 0; i < 2; i++)
                            {
                                NodeChild& child = nodes[0].GetChild(i);
                                if (child.IsNode())
                                {
                                    // Child is a node.
                                    nodesMetadata[child.GetNodeIndex()].SetParent(0, i);
                                }
                                else
                                {
                                    // Child is a leaf.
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

            return leafIndex < leaves.size() ? leaves.size() : -1;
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
        /// Checks every invariant of the tree and asserts on the first one that is broken. Debug builds only.
        /// Call it after Add, RemoveAtSwapBack and Refit. Between Update and Refit the node bounds are stale,
        /// so pass checkBounds = false there.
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

            // How many child slots point at each node and leaf: must be exactly 1 for every non-root node and every leaf.
            std::vector<int> nodeReferences(nodeCount, 0);
            std::vector<int> leafReferences(leafCount, 0);

            for (int n = 0; n < nodeCount; n++)
            {
                const Node& node = nodes[n];

                // The root uses as many slots as there are leaves (up to 2); every other node uses both.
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
                        // Also catches zeroed slots: index 0 would point at the root.
                        const int childNodeIndex = child.GetNodeIndex();
                        assert(childNodeIndex > 0 && childNodeIndex < nodeCount && "Node index out of range, or points at the root");

                        const NodeMetadata meta = nodesMetadata[childNodeIndex];
                        assert(meta.IsSet() && meta.GetParentNodeIndex() == n && meta.GetChildIndexInParent() == i
                            && "Node metadata doesn't point back at the slot holding it");

                        const Node& childNode = nodes[childNodeIndex];
                        assert(child.leafCount == childNode.ChildA.leafCount + childNode.ChildB.leafCount
                            && "Leaf count isn't the sum of the children's");

                        // Exact containment: Refit combines with min/max, so no tolerance is needed. NaN bounds fail here too.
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
#endif
        }
    };
}