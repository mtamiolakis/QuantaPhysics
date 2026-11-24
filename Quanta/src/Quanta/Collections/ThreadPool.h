#pragma once

#include <Quanta/JobSystem.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace Quanta::Collections
{
	// Runs one launch at a time: Launch publishes count indices, and the workers (and the caller, in Join) claim them with a CAS.
	// No lock while the workers are awake. Launches don't nest, and come from one thread at a time.
	// With a job system set, no threads are created and each index becomes one job of that system.
	class ThreadPool
	{
	public:
		using JobFunction = void (*)(void* context, int index);

		// workerCount includes the calling thread: without a job system, workerCount - 1 threads are created.
		explicit ThreadPool(int workerCount, const JobSystem& jobSystem = {});
		~ThreadPool();

		ThreadPool(const ThreadPool&) = delete;
		ThreadPool& operator=(const ThreadPool&) = delete;

		int GetWorkerCount() const { return workerCount; }

		// Starts function(context, i) for every i in [0, count), and returns at once: the caller can do other work, then Join.
		void Launch(JobFunction function, void* context, int count);

		// Claims the indices nobody took yet, then waits until all of them are done.
		void Join();

	private:
		static constexpr int kSpinCount = 4000;  // pauses before a worker sleeps (about 50 us): keeps it hot between the launches of a step
		static constexpr int kMaxExternalJobs = 64;

		// One index of a launch, as a job of the application's job system.
		struct ExternalJob
		{
			JobFunction function;
			void* context;
			int index;
		};

		int workerCount;
		JobSystem jobSystem;
		std::vector<std::thread> threads;

		ExternalJob externalJobs[kMaxExternalJobs];
		void* externalHandles[kMaxExternalJobs];
		int externalJobCount = 0;

		alignas(64) std::atomic<uint64_t> claim{ 0 };	// generation << 32 | next index
		alignas(64) std::atomic<int> remaining{ 0 };	// indices of the launch not done yet
		alignas(64) std::atomic<JobFunction> jobFunction{ nullptr };
		std::atomic<void*> jobContext{ nullptr };
		std::atomic<uint32_t> jobCount{ 0 };
		uint32_t generation = 0;						// the last launch; the caller's only

		alignas(64) std::atomic<int> sleepers{ 0 };
		std::mutex mutex;								// for sleeping and waking only
		std::condition_variable wake;
		bool stop = false;

		static uint32_t GenerationOf(uint64_t value) { return (uint32_t)(value >> 32); }
		static void RunExternalJob(void* job);

		void ClaimJobs(uint32_t generation);
		void WorkerMain();
	};
}