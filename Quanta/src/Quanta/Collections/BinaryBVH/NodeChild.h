#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Simd/Bounds4.h>    

namespace Quanta::Collections
{
    // Laid out as { min.xyz, index; max.xyz, leafCount }: the layout of Bounds4::Load/Store.
    struct alignas(16) NodeChild
    {
    private:
        /// <summary>
        /// Encodes an index to become a leaf index.
        /// </summary>
        /// <param name="index">The index to encode.</param>
        /// <returns>The encoded index (a value < 0).</returns>
        static int EncodeLeafIndex(int index)
        {
            return -1 - index;
        }

        /// <summary>
        /// Decodes an index to become a leaf index.
        /// </summary>
        /// <param name="encodedIndex">The index to decode.</param>
        /// <returns>The denoded index (a value >= 0).</returns>
        static int DecodeToLeafIndex(int encodedIndex)
        {
            return -1 - encodedIndex;
        }

    public:
        // The min of the bounding box.
        Math::Vector3 min;

        // The leaf or node index, depending on where this points to.
        int index;

        // The max of the bounding box.
        Math::Vector3 max;

        // The number of leaves in the subtree.
        int leafCount;

        bool IsLeaf() const
        {
            return index < 0;
        }

        /// <summary>
        /// Gets or sets the index of the leaf this points to.
        /// </summary>
        /// <remarks>Only valid when this nodechild is a leaf.</remarks>
        int GetLeafIndex() const
        {
            return DecodeToLeafIndex(index);
        }

        void SetLeafIndex(int index)
        {
            this->index = EncodeLeafIndex(index);
        }

        bool IsNode() const
        {
            return index >= 0;
        }

        /// <summary>
        /// Gets or sets the index of the node this points to.
        /// </summary>
        /// <remarks>Only valid when this NodeChild is a node.</remarks>
        int GetNodeIndex() const
        {
            return index;
        }

        void SetNodeIndex(int index)
        {
            this->index = index;
        }

        Simd::Bounds4 GetBounds() const
        {
            return Simd::Bounds4::Load(&min.x);
        }

        // Writes min and max, keeping index and leafCount.
        void SetBounds(const Simd::Bounds4& bounds)
        {
            bounds.Store(&min.x);
        }
    };

    static_assert(sizeof(NodeChild) == 32, "NodeChild must match the Bounds4 layout");
}