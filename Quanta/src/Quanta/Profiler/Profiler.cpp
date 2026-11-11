#include <qtpch.h>
#include "Profiler.h"

#if defined(QT_PROFILE)
namespace Quanta
{
	namespace
	{
		// Set once the profiler is being destroyed at exit: threads ending after that leave their lanes alone.
		std::atomic<bool> profilerGone{ false };

		struct ProfilerGoneGuard
		{
			~ProfilerGoneGuard() { profilerGone.store(true, std::memory_order_release); }
		};
	}

	Profiler& GetProfiler()
	{
		static Profiler profiler;
		static ProfilerGoneGuard guard;   // Made after the profiler, so destroyed before it
		return profiler;
	}

	namespace
	{
		// Here in the DLL: one per thread for the whole program, whichever module opens a zone.
		// Frees the thread's lane when the thread exits, so a new thread pool reuses the lanes of the old one.
		struct ThreadLane
		{
			int lane = -1;

			~ThreadLane()
			{
				if (lane >= 0 && !profilerGone.load(std::memory_order_acquire))
					GetProfiler().timeline.ReleaseLane(lane);
			}
		};

		thread_local ThreadLane threadLane;
	}

	int GetThreadLane()
	{
		if (threadLane.lane < 0)
			threadLane.lane = GetProfiler().timeline.RegisterLane();
		return threadLane.lane;
	}

	int64_t ProfileNow()
	{
		return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
	}
}
#endif
