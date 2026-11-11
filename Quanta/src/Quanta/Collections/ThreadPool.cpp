#include <qtpch.h>

#include "ThreadPool.h"

#include <Quanta/Platform.h>
#include <Quanta/Profiler/Profiler.h>

namespace Quanta::Collections
{
	ThreadPool::ThreadPool(int workerCount)
		: workerCount(std::max(workerCount, 1))
	{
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

	void ThreadPool::Enqueue(Task* task)
	{
		task->done.store(false, std::memory_order_relaxed);

		bool queued = false;
		{
			std::lock_guard lock(mutex);
			if (count < kQueueCapacity)
			{
				queue[(head + count) % kQueueCapacity] = task;
				count++;
				queued = true;
			}
		}

		if (!queued)
		{
			Run(task);  // full: run it here instead of failing
			return;
		}

		pending.fetch_add(1, std::memory_order_release);
		wake.notify_one();
	}

	void ThreadPool::Wait(Task* task)
	{
		while (!task->done.load(std::memory_order_acquire))
		{
			if (Task* other = TryPop())
			{
				Run(other);
			}
			else
			{
				QT_CPU_PAUSE();
			}
		}
	}

	Task* ThreadPool::TryPop()
	{
		if (pending.load(std::memory_order_acquire) == 0)
		{
			return nullptr;
		}

		std::lock_guard lock(mutex);
		if (count == 0)
		{
			return nullptr;
		}

		Task* task = queue[head];
		head = (head + 1) % kQueueCapacity;
		count--;
		pending.fetch_sub(1, std::memory_order_relaxed);
		return task;
	}

	void ThreadPool::Run(Task* task)
	{
		{
			// On the timeline: this thread is working. Closed before the task is marked done.
			QT_PROFILE_ZONE("Work");
			task->function(task->context);
		}
		task->done.store(true, std::memory_order_release);
	}

	void ThreadPool::WorkerMain()
	{
		for (;;)
		{
			if (Task* task = TryPop())
			{
				Run(task);
				continue;
			}

			// Spin a while: during a step the next task usually comes within microseconds.
			bool found = false;
			for (int i = 0; i < kSpinCount; i++)
			{
				if (pending.load(std::memory_order_relaxed) > 0)
				{
					found = true;
					break;
				}
				QT_CPU_PAUSE();
			}

			if (found)
			{
				continue;
			}

			// Nothing came: sleep until Enqueue or shutdown.
			std::unique_lock lock(mutex);
			wake.wait(lock, [this] { return stop || count > 0; });
			if (stop && count == 0)
			{
				return;
			}
		}
	}
}