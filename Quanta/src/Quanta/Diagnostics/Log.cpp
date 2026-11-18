#include <qtpch.h>

#include "Log.h"

#include <cstdarg>
#include <cstdio>

namespace Quanta
{
	namespace
	{
		// Info to stdout, Warning and Error to stderr.
		void DefaultLogFunction(LogLevel level, const char* message)
		{
			static const char* const kPrefixes[] = { "", "Warning: ", "Error: " };
			std::FILE* stream = level == LogLevel::Info ? stdout : stderr;
			std::fprintf(stream, "[Quanta] %s%s\n", kPrefixes[(int)level], message);
		}

		LogFunction logFunction = DefaultLogFunction;
	}

	void SetLogFunction(LogFunction function)
	{
		logFunction = function ? function : DefaultLogFunction;
	}

	void Log(LogLevel level, const char* format, ...)
	{
		char buffer[1024];
		va_list args;
		va_start(args, format);
		std::vsnprintf(buffer, sizeof(buffer), format, args);
		va_end(args);
		logFunction(level, buffer);
	}
}