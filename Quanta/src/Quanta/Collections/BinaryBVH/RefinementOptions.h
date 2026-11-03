#pragma once

namespace Quanta::Collections
{
    /// <summary>
    /// The refinement options for various operations in the BVH.
    /// </summary>
    enum class RefinementOptions
    {
        /// <summary>
        /// No refinement in the BVH.
        /// </summary>
        NoRefinement,

        /// <summary>
        /// Refine gradually, from the root to the leaf.
        /// </summary>
        TopDown,

        /// <summary>
        /// Refine gradually, from the leaf to the root.
        /// </summary>
        BottomUp,
    };
}