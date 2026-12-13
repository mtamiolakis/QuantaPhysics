#pragma once

#include <QUANTA_API.h>

namespace Quanta
{
	/**
	 * @brief How important a log message is.
	 * @ingroup Debugging
	 */
	enum class LogLevel
	{
		Info,		///< Information.
		Warning,	///< Something likely wrong that the engine can work around.
		Error		///< Something wrong that the engine can't work around.
	};

	/**
	 * @brief Receives each message the engine logs, already formatted. Filter by level here.
	 * @ingroup Debugging
	 */
	using LogFunction = void (*)(LogLevel level, const char* message);

	/**
	 * @brief Sends the engine's log messages to your function.
	 *
	 * By default, Info goes to stdout, and Warning and Error to stderr.
	 *
	 * @param function The function, or `nullptr` to restore the default.
	 * @ingroup Debugging
	 */
	QUANTA_API void SetLogFunction(LogFunction function);

	// Does logging. Used from the Engine
	QUANTA_API void Log(LogLevel level, const char* format, ...);
}

#ifdef QT_ENABLE_DIAGNOSTICS
#define QT_LOG_INFO(...)    ::Quanta::Log(::Quanta::LogLevel::Info, __VA_ARGS__)
#define QT_LOG_WARNING(...) ::Quanta::Log(::Quanta::LogLevel::Warning, __VA_ARGS__)
#define QT_LOG_ERROR(...)   ::Quanta::Log(::Quanta::LogLevel::Error, __VA_ARGS__)
#else
#define QT_LOG_INFO(...)    ((void)0)
#define QT_LOG_WARNING(...) ((void)0)
#define QT_LOG_ERROR(...)   ((void)0)
#endif