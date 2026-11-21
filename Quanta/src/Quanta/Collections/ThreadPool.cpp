#include <qtpch.h>

#include "ThreadPool.h"

#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Platform.h>
#include <Quanta/Profiler/Profiler.h>

namespace Quanta::Collections
{
	ThreadPool::ThreadPool(int workerCount, const JobSystem& jobSystem)
		: workerCount(std::max(workerCount, 1)), jobSystem(jobSystem)
	{
		// The application's job system brings its own threads.
		if (jobSystem.IsSet())
		{
			return;
		}

		threads.reserve(this->workerCount - 1);
		for (int i = 1; i < this->workerCount; i++)
		{
			threads.emplace_back(&ThreadPool::WorkerMain, this);
		}
	}

	ThreadPool::~ThreadPool()
	{
		{
			std::lock_guard lock(mutex);
			stop = true;
		}
		wake.notify_all();

		for (std::thread& thread : threads)
		{
			thread.join();
		}
	}

	void ThreadPool::Launch(JobFunction function, void* context, int count)
	{
		if (jobSystem.IsSet())
		{
			QT_ASSERT(count >= 0 && count <= kMaxExternalJobs, "Too many jobs in one launch");

			externalJobCount = count;
			for (int i = 0; i < count; i++)
			{
				externalJobs[i] = { function, context, i };
			}

			// Index 0 stays for the caller, in Join: the step progresses even if every worker is busy.
			for (int i = 1; i < count; i++)
			{
				externalHandles[i] = jobSystem.enqueueJob(&ThreadPool::RunExternalJob, &externalJobs[i], jobSystem.userContext);
			}
			return;
		}

		// Close the last launch first: a worker still holding its claim then fails its CAS, instead of claiming against the new fields.
		claim.store(((uint64_t)generation << 32) | 0xFFFFFFFFull, std::memory_order_seq_cst);

		jobFunction.store(function, std::memory_order_relaxed);
		jobContext.store(context, std::memory_order_relaxed);
		jobCount.store((uint32_t)count, std::memory_order_relaxed);
		remaining.store(count, std::memory_order_relaxed);

		generation++;
		claim.store((uint64_t)generation << 32, std::memory_order_seq_cst);

		// Seq_cst with the sleeper's count: either it sees the new launch before it sleeps, or this sees it sleeping.
		if (sleepers.load(std::memory_order_seq_cst) > 0)
		{
			{ std::lock_guard lock(mutex); }
			wake.notify_all();
		}
	}

	void ThreadPool::Join()
	{
		if (jobSystem.IsSet())
		{
			if (externalJobCount > 0)
			{
				RunExternalJob(&externalJobs[0]);
			}

			// A null handle ran inline, inside enqueueJob.
			for (int i = 1; i < externalJobCount; i++)
			{
				if (externalHandles[i] != nullptr)
				{
					jobSystem.finishJob(externalHandles[i], jobSystem.userContext);
				}
			}

			externalJobCount = 0;
			return;
		}

		ClaimJobs(generation);

		while (remaining.load(std::memory_order_acquire) > 0)
		{
			QT_CPU_PAUSE();
		}
	}

	void ThreadPool::RunExternalJob(void* job)
	{
		const ExternalJob& externalJob = *static_cast<const ExternalJob*>(job);

		// On the timeline: this thread is working.
		QT_PROFILE_ZONE("Work");
		externalJob.function(externalJob.context, externalJob.index);
	}

	void ThreadPool::ClaimJobs(uint32_t gen)
	{
		uint64_t value = claim.load(std::memory_order_acquire);
		for (;;)
		{
			if (GenerationOf(value) != gen)
			{
				return;
			}

			const JobFunction function = jobFunction.load(std::memory_order_relaxed);
			void* context = jobContext.load(std::memory_order_relaxed);
			const uint32_t count = jobCount.load(std::memory_order_relaxed);
			const uint32_t index = (uint32_t)value;
			if (index >= count)
			{
				return;
			}

			// Succeeds only while the claim is still the one read above: then the fields are this launch's.
			if (claim.compare_exchange_weak(value, value + 1, std::memory_order_acq_rel, std::memory_order_acquire))
			{
				{
					// On the timeline: this thread is working.
					QT_PROFILE_ZONE("Work");
					function(context, (int)index);
				}
				remaining.fetch_sub(1, std::memory_order_release);
				value = claim.load(std::memory_order_acquire);
			}
		}
	}

	void ThreadPool::WorkerMain()
	{
		uint32_t seen = GenerationOf(claim.load(std::memory_order_acquire));

		for (;;)
		{
			// Spin a while: during a step the next launch usually comes within microseconds.
			bool launched = false;
			for (int i = 0; i < kSpinCount; i++)
			{
				if (GenerationOf(claim.load(std::memory_order_relaxed)) != seen)
				{
					launched = true;
					break;
				}
				QT_CPU_PAUSE();
			}

			if (!launched)
			{
				// Nothing came: sleep until a launch or shutdown.
				std::unique_lock lock(mutex);
				sleepers.fetch_add(1, std::memory_order_seq_cst);
				wake.wait(lock, [&] { return stop || GenerationOf(claim.load(std::memory_order_seq_cst)) != seen; });
				sleepers.fetch_sub(1, std::memory_order_relaxed);

				if (stop)
				{
					return;
				}
			}

			seen = GenerationOf(claim.load(std::memory_order_acquire));
			ClaimJobs(seen);
		}
	}
}