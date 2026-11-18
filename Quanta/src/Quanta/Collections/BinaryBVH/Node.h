#pragma once

#include <Quanta/Collections/BinaryBVH/NodeChild.h>

#include <stdint.h>
#include <Quanta/Diagnostics/Assert.h>

namespace Quanta::Collections
{
    /// <summary>
    /// An internal node in the BVH. It contains two child nodes, which can be either internal or leaf nodes.
    /// </summary>
    struct alignas(64) Node // One cache line.
    {
        NodeChild ChildA;
        NodeChild ChildB;

        NodeChild& GetChild(int index)
        {
            return index == 0 ? ChildA : ChildB;
        }

        const NodeChild& GetChild(int index) const
        {
            return index == 0 ? ChildA : ChildB;
        }
    };

    static_assert(sizeof(Node) == 64, "Node must fill one cache line");

    /// <summary>
    /// Metadata for each node, storing information for its parent. 
    /// Stored separately from the node itself, since it only used in specific cases.
    /// </summary>
    struct NodeMetadata
    {
        uint32_t packedValue;

        static constexpr int k_ValidityBitShift = 31;
        static constexpr uint32_t k_ValidityBitMask = 0b10000000000000000000000000000000;
        static constexpr int k_ChildIndexInParentShift = 30;
        static constexpr uint32_t k_ChildIndexInParentMask = 0b01000000000000000000000000000000;

        // Set when a leaf below this node moved since the last rebuild. SetParent keeps it, Clear resets it.
        static constexpr uint32_t k_MovedBitMask = 0b00100000000000000000000000000000;
        static constexpr uint32_t k_ParentNodeIndexMask = 0b00011111111111111111111111111111;

        /// <summary>
        /// Initializes a new, empty instance, of the <see cref="NodeMetadata"/> struct.
        /// </summary>
        NodeMetadata()
            : packedValue(0u)
        {}

        /// <summary>
        /// Initializes a new instance of the <see cref="NodeMetadata"/> struct.
        /// </summary>
        /// <param name="parentNodeIndex">The index of the node this node is child of.</param>
        /// <param name="childIndexInParent">The child index (0 or 1) this node has in the parent node.</param>
        NodeMetadata(int parentNodeIndex, int childIndexInParent)
        {
            QT_ASSERT((childIndexInParent & ~1) == 0, "Only index 0 or 1 is valid");

            packedValue = (1u << k_ValidityBitShift) | (((uint32_t)childIndexInParent << k_ChildIndexInParentShift) & k_ChildIndexInParentMask) | ((uint32_t)parentNodeIndex & k_ParentNodeIndexMask);
        }

        /// <summary>
        /// Gets a value indicating whether the metadata is set.
        /// </summary>
        bool IsSet() const
        {
            return (packedValue & k_ValidityBitMask) != 0;
        }

        /// <summary>
        /// Gets the node index of the parent of this node.
        /// </summary>
        int GetParentNodeIndex() const
        {
            return (int)(packedValue & k_ParentNodeIndexMask);
        }

        /// <summary>
        /// Gets the child index (0 or 1) this node has in the parent node.
        /// </summary>
        int GetChildIndexInParent() const
        {
            return (int)((packedValue & k_ChildIndexInParentMask) >> k_ChildIndexInParentShift);
        }

        /// <summary>
        /// Gets whether a leaf below this node moved since the last rebuild.
        /// </summary>
        bool IsMoved() const
        {
            return (packedValue & k_MovedBitMask) != 0;
        }

        /// <summary>
        /// Marks that a leaf below this node moved.
        /// </summary>
        void SetMoved()
        {
            packedValue |= k_MovedBitMask;
        }

        /// <summary>
        /// Sets the parent and the index of the node in the parent.
        /// </summary>
        /// <param name="parentNodeIndex"></param>
        /// <param name="childIndexInParent"></param>
        void SetParent(int parentNodeIndex, int childIndexInParent)
        {
            packedValue = (packedValue & k_MovedBitMask) | (1u << k_ValidityBitShift) | (((uint32_t)childIndexInParent << k_ChildIndexInParentShift) & k_ChildIndexInParentMask) | ((uint32_t)parentNodeIndex & k_ParentNodeIndexMask);
        }

        /// <summary>
        /// Clears the metadata.
        /// </summary>
        void Clear()
        {
            packedValue = 0;
        }
    };
}