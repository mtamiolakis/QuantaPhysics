#pragma once

#include <Quanta/Collections/ThreadPool.h>

#include <type_traits>

namespace Quanta::Utilities
{
	// A call splits its items into at most this many blocks per worker: enough output slots for per-block results.
	constexpr int kBlocksPerWorker = 4;

	// Processes [startIndex, endIndex).
	// workerIndex is in [0, workerCount) and is unique among the calls running at the same time, so it can index per-worker scratch memory.
	// blockIndex is in [0, kBlocksPerWorker * workerCount) and always covers the same items for the same inputs, whichever worker runs it:
	// results kept per block, and gathered in block order, come out in the same order on every run.
	using ParallelForFunction = void (*)(int startIndex, int endIndex, int workerIndex, int blockIndex, void* context);

	// Splits [0, itemCount) into blocks of at least minBlockSize, which the workers (the caller included) claim
	// until none are left. Returns when all the work is done.
	void ParallelFor(Quanta::Collections::ThreadPool& pool, int itemCount, int minBlockSize, ParallelForFunction function, void* context);

	// Lambda version: f(startIndex, endIndex, workerIndex, blockIndex).
	template<typename F>
	void ParallelFor(Quanta::Collections::ThreadPool& pool, int itemCount, int minBlockSize, F&& f)
	{
		using Function = std::remove_reference_t<F>;
		ParallelFor(pool, itemCount, minBlockSize,
			[](int startIndex, int endIndex, int workerIndex, int blockIndex, void* context)
			{
				(*static_cast<Function*>(context))(startIndex, endIndex, workerIndex, blockIndex);
			},
			const_cast<void*>(static_cast<const void*>(&f)));
	}
}