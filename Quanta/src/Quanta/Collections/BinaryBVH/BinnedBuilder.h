#pragma once

#include <Quanta/Collections/BinaryBVH/Node.h>
#include <Quanta/Collections/BinaryBVH/NodeChild.h>
#include <Quanta/Collections/BinaryBVH/Leaf.h>
#include <Quanta/Simd/Bounds4.h>
#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>

#include <vector>
#include <cstdint>
#include <cfloat>
#include <Quanta/Diagnostics/Assert.h>
#include <algorithm>
#include <utility>

namespace Quanta::Collections
{
    /// <summary>
    /// How the builder splits a group of subtrees in two.
    /// </summary>
    enum class BuildHeuristic
    {
        /// <summary>
        /// Surface area heuristic over centroid bins.
        /// </summary>
        BinnedSAH,

        // TODO: Add a median split here if we detect large spikes from rebuilds in the profiler. Faster builds, slightly worse queries.
    };

    /// <summary>
    /// Builds a tree, or the top part of one, from a list of subtrees: leaves, or existing nodes kept whole.
    /// </summary>
    class BinnedBuilder
    {
    private:
        struct Task
        {
            int node;
            int begin;
            int end;
        };

    public:
        static constexpr int kMaxBinCount = 16;
        static constexpr int kParallelItems = 4096;  // smaller builds stay on one thread
        static constexpr int kJobItems = 512;        // fixed, so the tree doesn't depend on the worker count

        BuildHeuristic heuristic = BuildHeuristic::BinnedSAH;

        /// <summary>
        /// Builds a tree over the items into the given node slots. The first slot becomes the top node,
        /// whose metadata is left to the caller. Children always get later slots than their parents.
        /// </summary>
        /// <param name="items">At least 2 subtrees. Reordered in place.</param>
        /// <param name="slots">items.size() - 1 node indices to build into.</param>
        void Build(std::vector<NodeChild>& items, const std::vector<int>& slots,
                   std::vector<Node>& nodes, std::vector<NodeMetadata>& metadata, std::vector<Leaf>& leaves)
        {
            const int count = (int)items.size();
            QT_ASSERT(count >= 2 && (int)slots.size() == count - 1, "A build needs at least 2 items and one slot fewer");

            binIndices.resize(count);
            tasks.clear();
            tasks.push_back({ slots[0], 0, count });
            int nextSlot = 1;

            while (!tasks.empty())
            {
                const Task task = tasks.back();
                tasks.pop_back();
                SplitTask(task, items, slots, nextSlot, nodes, metadata, leaves, tasks);
            }

            QT_ASSERT(nextSlot == count - 1, "The build didn't fill every node slot");
        }

        /// <summary>
        /// Same as Build, for large builds: the top splits on the caller, then the subtrees below them in parallel on the pool.
        /// </summary>
        void BuildParallel(std::vector<NodeChild>& items, const std::vector<int>& slots,
                           std::vector<Node>& nodes, std::vector<NodeMetadata>& metadata, std::vector<Leaf>& leaves, ThreadPool& pool)
        {
            const int count = (int)items.size();
            if (pool.GetWorkerCount() == 1 || count < kParallelItems)
            {
                Build(items, slots, nodes, metadata, leaves);
                return;
            }

            binIndices.resize(count);
            tasks.clear();
            subtrees.clear();
            tasks.push_back({ slots[0], 0, count });
            int nextSlot = 1;

            // The top splits, on this thread.
            while (!tasks.empty())
            {
                const Task task = tasks.back();
                tasks.pop_back();

                if (task.end - task.begin <= kJobItems)
                    subtrees.push_back(task);
                else
                    SplitTask(task, items, slots, nextSlot, nodes, metadata, leaves, tasks);
            }

            // A subtree of n items fills n - 2 more slots, all after the top's: children still come after their parents.
            subtreeSlots.resize(subtrees.size());
            for (size_t i = 0; i < subtrees.size(); i++)
            {
                subtreeSlots[i] = nextSlot;
                nextSlot += subtrees[i].end - subtrees[i].begin - 2;
            }
            QT_ASSERT(nextSlot == count - 1, "The build didn't fill every node slot");

            // Subtrees own disjoint items, slots and binIndices: they can share everything but their task stacks.
            workerTasks.resize(pool.GetWorkerCount());
            Utilities::ParallelFor(pool, (int)subtrees.size(), 1, [&](int start, int end, int workerIndex, int)
                {
                    std::vector<Task>& stack = workerTasks[workerIndex];
                    for (int s = start; s < end; s++)
                    {
                        int slot = subtreeSlots[s];
                        stack.clear();
                        stack.push_back(subtrees[s]);
                        while (!stack.empty())
                        {
                            const Task task = stack.back();
                            stack.pop_back();
                            SplitTask(task, items, slots, slot, nodes, metadata, leaves, stack);
                        }
                    }
                });
        }

    private:
        // Items [begin, middle) go to child A and [middle, end) to child B.
        struct Split
        {
            int middle;
            Simd::Bounds4 bounds[2];
            int leafCounts[2];
        };

        std::vector<Task> tasks;
        std::vector<Task> subtrees;                 // the parallel jobs
        std::vector<int> subtreeSlots;              // each job's first extra slot
        std::vector<std::vector<Task>> workerTasks; // per worker
        std::vector<uint8_t> binIndices;

        // Splits a task's items between its node's two children. A child with more than one item takes slots[nextSlot++] and goes on 'out'.
        void SplitTask(const Task& task, std::vector<NodeChild>& items, const std::vector<int>& slots, int& nextSlot,
                       std::vector<Node>& nodes, std::vector<NodeMetadata>& metadata, std::vector<Leaf>& leaves, std::vector<Task>& out)
        {
            const Split split = FindSplit(items, task.begin, task.end);
            const int begins[2] = { task.begin, split.middle };
            const int ends[2] = { split.middle, task.end };
            int childTasks[2] = { -1, -1 };

            for (int i = 0; i < 2; i++)
            {
                NodeChild& child = nodes[task.node].GetChild(i);

                if (ends[i] - begins[i] == 1)
                {
                    // A single subtree goes straight into the slot.
                    child = items[begins[i]];

                    if (child.IsLeaf())
                        leaves[child.GetLeafIndex()] = Leaf(task.node, i);
                    else
                        metadata[child.GetNodeIndex()].SetParent(task.node, i);
                }
                else
                {
                    const int slot = slots[nextSlot++];

                    child.SetBounds(split.bounds[i]);
                    child.SetNodeIndex(slot);
                    child.leafCount = split.leafCounts[i];

                    metadata[slot] = NodeMetadata(task.node, i); // Clears the moved flag.
                    childTasks[i] = slot;
                }
            }

            // B first, so A is built next (depth first).
            if (childTasks[1] >= 0) out.push_back({ childTasks[1], begins[1], ends[1] });
            if (childTasks[0] >= 0) out.push_back({ childTasks[0], begins[0], ends[0] });
        }

        Split FindSplit(std::vector<NodeChild>& items, int begin, int end)
        {
            using namespace Simd;

            const int count = end - begin;
            if (count == 2)
                return SplitAt(items, begin, end, begin + 1);

            // TODO: Pass the centroid bounds down from the parent's binning if we detect large spikes from builds in the profiler.
            // Centroids as min + max, unscaled.
            Float4 centroidMin = Splat(FLT_MAX);
            Float4 centroidMax = Splat(-FLT_MAX);
            for (int i = begin; i < end; i++)
            {
                const Bounds4 bounds = items[i].GetBounds();
                const Float4 centroid = bounds.min + bounds.max;
                centroidMin = Min(centroidMin, centroid);
                centroidMax = Max(centroidMax, centroid);
            }

            const Math::Vector3 origin = ToVector3(centroidMin);
            const Math::Vector3 extent = ToVector3(centroidMax - centroidMin);

            int axis = 0;
            if (extent.y > extent[axis]) axis = 1;
            if (extent.z > extent[axis]) axis = 2;

            // All centroids coincide: split by count.
            if (!(extent[axis] > 1e-12f))
                return SplitAt(items, begin, end, begin + count / 2);

            switch (heuristic)
            {
            case BuildHeuristic::BinnedSAH:
            default:
                return FindBinnedSAHSplit(items, begin, end, axis, origin[axis], extent[axis]);
            }
        }

        // TODO: Add a sort-and-sweep (exact SAH) for small counts here if query costs on built trees show up in the profiler.
        Split FindBinnedSAHSplit(std::vector<NodeChild>& items, int begin, int end, int axis, float origin, float extent)
        {
            using namespace Simd;

            const int count = end - begin;
            const int binCount = std::min(count, kMaxBinCount);
            const float scale = (float)binCount / extent;

            Bounds4 binBounds[kMaxBinCount];
            int binLeafCounts[kMaxBinCount];
            int binItemCounts[kMaxBinCount];
            for (int b = 0; b < binCount; b++)
            {
                binBounds[b] = Bounds4::Empty();
                binLeafCounts[b] = 0;
                binItemCounts[b] = 0;
            }

            for (int i = begin; i < end; i++)
            {
                const NodeChild& item = items[i];
                const float centroid = item.min[axis] + item.max[axis];
                const int bin = std::min(binCount - 1, std::max(0, (int)((centroid - origin) * scale)));

                binIndices[i] = (uint8_t)bin;
                binBounds[bin].Encapsulate(item.GetBounds());
                binLeafCounts[bin] += item.leafCount;
                binItemCounts[bin]++;
            }

            // Sweep from the right: the cost of each candidate's B side.
            float rightCosts[kMaxBinCount];
            int rightItemCounts[kMaxBinCount];
            {
                Bounds4 bounds = Bounds4::Empty();
                int leafCount = 0;
                int itemCount = 0;
                for (int b = binCount - 1; b > 0; b--)
                {
                    bounds.Encapsulate(binBounds[b]);
                    leafCount += binLeafCounts[b];
                    itemCount += binItemCounts[b];
                    rightCosts[b] = bounds.HalfSurfaceArea() * (float)leafCount;
                    rightItemCounts[b] = itemCount;
                }
            }

            // Sweep from the left: bins [0, b] go to A. Cost = area(A)·leaves(A) + area(B)·leaves(B).
            int bestBin = -1;
            float bestCost = FLT_MAX;
            {
                Bounds4 bounds = Bounds4::Empty();
                int leafCount = 0;
                int itemCount = 0;
                for (int b = 0; b < binCount - 1; b++)
                {
                    bounds.Encapsulate(binBounds[b]);
                    leafCount += binLeafCounts[b];
                    itemCount += binItemCounts[b];

                    if (itemCount == 0 || rightItemCounts[b + 1] == 0)
                        continue;

                    const float cost = bounds.HalfSurfaceArea() * (float)leafCount + rightCosts[b + 1];
                    if (cost < bestCost)
                    {
                        bestCost = cost;
                        bestBin = b;
                    }
                }
            }

            if (bestBin < 0)
                return SplitAt(items, begin, end, begin + count / 2);

            // Partition the items: bins up to bestBin first.
            int i = begin;
            int j = end - 1;
            while (i <= j)
            {
                if (binIndices[i] <= bestBin)
                {
                    i++;
                }
                else
                {
                    std::swap(items[i], items[j]);
                    std::swap(binIndices[i], binIndices[j]);
                    j--;
                }
            }

            Split split;
            split.middle = i;
            split.bounds[0] = Bounds4::Empty();
            split.bounds[1] = Bounds4::Empty();
            split.leafCounts[0] = 0;
            split.leafCounts[1] = 0;
            for (int b = 0; b < binCount; b++)
            {
                const int side = b <= bestBin ? 0 : 1;
                split.bounds[side].Encapsulate(binBounds[b]);
                split.leafCounts[side] += binLeafCounts[b];
            }

            return split;
        }

        // Splits at a given item, keeping the current order.
        static Split SplitAt(const std::vector<NodeChild>& items, int begin, int end, int middle)
        {
            Split split;
            split.middle = middle;
            split.bounds[0] = Simd::Bounds4::Empty();
            split.bounds[1] = Simd::Bounds4::Empty();
            split.leafCounts[0] = 0;
            split.leafCounts[1] = 0;

            for (int i = begin; i < end; i++)
            {
                const int side = i < middle ? 0 : 1;
                split.bounds[side].Encapsulate(items[i].GetBounds());
                split.leafCounts[side] += items[i].leafCount;
            }

            return split;
        }
    };
}
