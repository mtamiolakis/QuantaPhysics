#pragma once

#include <vector>

namespace Quanta::Collections
{
    /// <summary>
    /// The node stack of a tree traversal. Only very deep trees spill into the heap.
    /// </summary>
    class TraversalStack
    {
    public:
        static constexpr int kInlineCapacity = 64;

        void Push(int nodeIndex)
        {
            if (count < kInlineCapacity)
                inlineEntries[count] = nodeIndex;
            else
                overflow.push_back(nodeIndex);

            count++;
        }

        int Pop()
        {
            count--;

            if (count < kInlineCapacity)
                return inlineEntries[count];

            const int nodeIndex = overflow.back();
            overflow.pop_back();
            return nodeIndex;
        }

        bool IsEmpty() const
        {
            return count == 0;
        }

    private:
        int inlineEntries[kInlineCapacity];
        int count = 0;
        std::vector<int> overflow;
    };
}
