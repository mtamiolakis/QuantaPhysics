#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

namespace Quanta::Collections
{
	using TaskFunction = void (*)(void* context);

	// The caller owns the task's memory (usually on its stack) and must Wait on it before it goes out of scope.
	struct Task
	{
		TaskFunction function = nullptr;
		void* context = nullptr;
		std::atomic<bool> done{ false };
	};

	class ThreadPool
	{
	public:
		// workerCount includes the calling thread: workerCount - 1 threads are created.
		explicit ThreadPool(int workerCount);
		~ThreadPool();

		ThreadPool(const ThreadPool&) = delete;
		ThreadPool& operator=(const ThreadPool&) = delete;

		int GetWorkerCount() const { return workerCount; }

		void Enqueue(Task* task);

		// Runs other queued tasks while waiting, so the caller never sits idle.
		void Wait(Task* task);

	private:
		static constexpr int kQueueCapacity = 256;
		static constexpr int kSpinCount = 4000;  // pauses before a worker sleeps; keeps it hot between substeps

		int workerCount;
		std::vector<std::thread> threads;

		std::mutex mutex;
		std::condition_variable wake;
		Task* queue[kQueueCapacity];
		int head = 0;
		int count = 0;
		bool stop = false;
		std::atomic<int> pending{ 0 };  // lets workers check for work without taking the lock

		void WorkerMain();
		Task* TryPop();
		static void Run(Task* task);
	};
}