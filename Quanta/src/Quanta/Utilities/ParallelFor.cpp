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

		// One worker's share: claims blocks until none are left.
		void RunBlocks(void* context, int workerIndex)
		{
			ParallelForShared& shared = *static_cast<ParallelForShared*>(context);

			for (;;)
			{
				const int block = shared.nextBlock.fetch_add(1, std::memory_order_relaxed);
				if (block >= shared.blockCount)
				{
					return;
				}

				const int start = block * shared.blockSize;
				const int end = std::min(start + shared.blockSize, shared.itemCount);
				shared.function(start, end, workerIndex, block, shared.context);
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

		// Launch indices are unique among the running shares, so they serve as worker indices.
		pool.Launch(&RunBlocks, &shared, std::min(workerCount, blockCount));
		pool.Join();
	}
}