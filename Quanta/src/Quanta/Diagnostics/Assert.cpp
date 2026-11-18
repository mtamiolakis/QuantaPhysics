#include <qtpch.h>

#include "Assert.h"
#include "Log.h"

namespace Quanta
{
	namespace
	{
		// Logs the failure as an Error, then breaks.
		bool DefaultAssertFunction(const char* expression, const char* message, const char* file, uint32_t line)
		{
			if (message)
				Log(LogLevel::Error, "%s(%u): assert failed: %s (%s)", file, line, expression, message);
			else
				Log(LogLevel::Error, "%s(%u): assert failed: %s", file, line, expression);
			return true;
		}

		AssertFunction assertFunction = DefaultAssertFunction;
	}

	void SetAssertFunction(AssertFunction function)
	{
		assertFunction = function ? function : DefaultAssertFunction;
	}

	namespace Detail
	{
		bool AssertFailed(const char* expression, const char* message, const char* file, uint32_t line)
		{
			return assertFunction(expression, message, file, line);
		}
	}
}