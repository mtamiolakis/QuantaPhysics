#pragma once

#include <QUANTA_API.h>

namespace Quanta
{
	enum class LogLevel
	{
		Info,
		Warning,
		Error
	};

	// Receives each message the engine logs, already formatted. To filter by level, check it here.
	using LogFunction = void (*)(LogLevel level, const char* message);

	// Replaces the log output (default: Info to stdout, Warning and Error to stderr). nullptr restores the default.
	QUANTA_API void SetLogFunction(LogFunction function);

	// printf-style. Messages longer than 1023 characters are cut. Pass handles and vectors as numbers: (int)handle, v.x.
	QUANTA_API void Log(LogLevel level, const char* format, ...);
}

#ifdef QT_ENABLE_DIAGNOSTICS
#define QT_LOG_INFO(...)    ::Quanta::Log(::Quanta::LogLevel::Info, __VA_ARGS__)
#define QT_LOG_WARNING(...) ::Quanta::Log(::Quanta::LogLevel::Warning, __VA_ARGS__)
#define QT_LOG_ERROR(...)   ::Quanta::Log(::Quanta::LogLevel::Error, __VA_ARGS__)
#else
#define QT_LOG_INFO(...)
#define QT_LOG_WARNING(...)
#define QT_LOG_ERROR(...)
#endif