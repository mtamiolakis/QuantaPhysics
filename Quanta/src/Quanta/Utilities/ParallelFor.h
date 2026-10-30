#pragma once

#include <Quanta/Collections/ThreadPool.h>

#include <type_traits>

namespace Quanta::Utilities
{
	// Processes [startIndex, endIndex). workerIndex is in [0, workerCount) and is unique among the calls running at the same time,
	// so it can index per-worker scratch memory.
	using ParallelForFunction = void (*)(int startIndex, int endIndex, int workerIndex, void* context);

	// Splits [0, itemCount) into blocks of at least minBlockSize, which the workers (the caller included) claim
	// until none are left. Returns when all the work is done.
	void ParallelFor(Quanta::Collections::ThreadPool& pool, int itemCount, int minBlockSize, ParallelForFunction function, void* context);

	// Lambda version: f(startIndex, endIndex, workerIndex).
	template<typename F>
	void ParallelFor(Quanta::Collections::ThreadPool& pool, int itemCount, int minBlockSize, F&& f)
	{
		using Function = std::remove_reference_t<F>;
		ParallelFor(pool, itemCount, minBlockSize,
			[](int startIndex, int endIndex, int workerIndex, void* context)
			{
				(*static_cast<Function*>(context))(startIndex, endIndex, workerIndex);
			},
			const_cast<void*>(static_cast<const void*>(&f)));
	}
}