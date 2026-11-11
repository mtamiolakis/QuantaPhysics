#include <qtpch.h>
#include "Profiler.h"

#if defined(QT_PROFILE)
namespace Quanta
{
	Profiler& GetProfiler()
	{
		static Profiler profiler;
		return profiler;
	}

	namespace
	{
		// Here in the DLL: one per thread for the whole program, whichever module opens a zone.
		thread_local int threadLane = -1;
	}

	int GetThreadLane()
	{
		if (threadLane < 0)
			threadLane = GetProfiler().timeline.RegisterLane();
		return threadLane;
	}

	int64_t ProfileNow()
	{
		return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
	}
}
#endif
