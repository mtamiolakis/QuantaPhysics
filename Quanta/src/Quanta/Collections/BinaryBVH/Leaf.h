#pragma once

#include <Quanta/Diagnostics/Assert.h>
#include <stdint.h>

namespace Quanta::Collections
{
    /// <summary>
    /// Leaf node in the BVH.
    /// </summary>
    struct Leaf
    {
    private:
        uint32_t packedValue;

    public:
        Leaf()
            : packedValue(0u)
        {}

        /// <summary>
        /// Initializes a new instance of the <see cref="Leaf"/> struct.
        /// </summary>
        /// <param name="parentNodeIndex">The index of the node this leaf is child of.</param>
        /// <param name="childIndexInParent">The child index (0 or 1) this leaf has in the parent node.</param>
        Leaf(int parentNodeIndex, int childIndexInParent)
        {
            QT_ASSERT((childIndexInParent & ~1) == 0, "Only index 0 or 1 is valid");

            packedValue = ((uint32_t)parentNodeIndex & 0x7FFFFFFF) | ((uint32_t)childIndexInParent << 31);
        }

        /// <summary>
        /// Gets the node index this leaf is held by.
        /// </summary>
        int GetParentNodeIndex() const
        {
            return (int)(packedValue & 0x7FFFFFFF);
        }

        /// <summary>
        /// Gets the child index (0 or 1) this leaf has in the parent node.
        /// </summary>
        int GetChildIndexInParent() const
        {
            return (int)((packedValue & 0x80000000) >> 31);
        }
    };
}