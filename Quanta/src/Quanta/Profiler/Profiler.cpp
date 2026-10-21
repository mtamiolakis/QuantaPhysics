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
}
#endif