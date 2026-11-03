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
        int ItemCount() const
        {
            return leaves.size();
        }

        /// <summary>
        /// Adds the given bounding box to the tree and returns its leaf index.
        /// </summary>
        /// <param name="bounds">The bounding box to add to the BVH.</param>
        /// <param name="refinement">How to refine the BVH tree after adding.</param>
        /// <returns>The index of the leaf this bounding box will be located in.</returns>
        int Add(Simd::Bounds4 bounds, RefinementOptions refinement = RefinementOptions::NoRefinement)
        {
            using namespace Simd;

            int newLeafIndex = -1;

            // Are we still in the root node?
            if (leaves.size() < 2)
            {
                NodeChild& leafChild = leaves.empty() ? nodes[0].ChildA : nodes[0].ChildB;
                leafChild.SetBounds(bounds);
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
                    Bounds4 combinedA = Bounds4::Combine(bounds, node.ChildA.GetBounds());
                    Bounds4 combinedB = Bounds4::Combine(bounds, node.ChildB.GetBounds());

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
                        newNode.ChildA.SetBounds(bounds);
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
        /// Clear the BVH and all its internal data.
        /// </summary>
        void Clear()
        {
            leaves.clear();
            InitializeRoot();
        }
	};
}