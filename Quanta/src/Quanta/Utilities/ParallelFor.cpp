#include <qtpch.h>

#include "ParallelFor.h"

#include <Quanta/Profiler/Profiler.h>

namespace Quanta::Utilities
{
	namespace
	{
		constexpr int kMaxWorkers = 64;

		struct ParallelForShared
		{
			std::atomic<int> nextBlock{ 0 };
			int blockSize = 0;
			int blockCount = 0;
			int itemCount = 0;
			ParallelForFunction function = nullptr;
			void* context = nullptr;
		};

		struct ParallelForTask
		{
			Quanta::Collections::Task task;
			ParallelForShared* shared = nullptr;
			int workerIndex = 0;
		};

		void RunBlocks(void* taskContext)
		{
			ParallelForTask* task = static_cast<ParallelForTask*>(taskContext);
			ParallelForShared& shared = *task->shared;

			for (;;)
			{
				const int block = shared.nextBlock.fetch_add(1, std::memory_order_relaxed);
				if (block >= shared.blockCount)
				{
					return;
				}

				const int start = block * shared.blockSize;
				const int end = std::min(start + shared.blockSize, shared.itemCount);
				shared.function(start, end, task->workerIndex, block, shared.context);
			}
		}
	}

	void ParallelFor(Quanta::Collections::ThreadPool& pool, int itemCount, int minBlockSize, ParallelForFunction function, void* context)
	{
		if (itemCount <= 0)
		{
			return;
		}

		const int workerCount = std::min(pool.GetWorkerCount(), kMaxWorkers);

		// About kBlocksPerWorker blocks per worker, so a fast worker can take over a slow one's share; never smaller than minBlockSize.
		// The block size never goes below itemCount / targetBlocks, so there are never more than targetBlocks blocks.
		const int targetBlocks = kBlocksPerWorker * workerCount;
		const int blockSize = std::max(std::max(minBlockSize, 1), (itemCount + targetBlocks - 1) / targetBlocks);
		const int blockCount = (itemCount + blockSize - 1) / blockSize;

		if (workerCount == 1 || blockCount == 1)
		{
			function(0, itemCount, 0, 0, context);
			return;
		}

		ParallelForShared shared;
		shared.blockSize = blockSize;
		shared.blockCount = blockCount;
		shared.itemCount = itemCount;
		shared.function = function;
		shared.context = context;

		const int taskCount = std::min(workerCount, blockCount);
		ParallelForTask tasks[kMaxWorkers];
		for (int i = 0; i < taskCount; i++)
		{
			tasks[i].task.function = &RunBlocks;
			tasks[i].task.context = &tasks[i];
			tasks[i].shared = &shared;
			tasks[i].workerIndex = i;
		}

		for (int i = 1; i < taskCount; i++)
		{
			pool.Enqueue(&tasks[i].task);
		}

		// The caller is worker 0.
		{
			// On the timeline: the caller works too, before it waits for the others.
			QT_PROFILE_ZONE("Work");
			RunBlocks(&tasks[0]);
		}

		for (int i = 1; i < taskCount; i++)
		{
			pool.Wait(&tasks[i].task);
		}
	}
}