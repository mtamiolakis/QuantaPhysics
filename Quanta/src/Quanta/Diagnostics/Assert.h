#pragma once

#include <QUANTA_API.h>

#include <cstdint>

namespace Quanta
{
	// Called when a QT_ASSERT fails; message is nullptr if the assert has none. Return true to break into the debugger.
	using AssertFunction = bool (*)(const char* expression, const char* message, const char* file, uint32_t line);

	// Replaces the assert handler (default: logs an Error and breaks). 
	// nullptr restores the default.
	QUANTA_API void SetAssertFunction(AssertFunction function);

	namespace Detail
	{
		QUANTA_API bool AssertFailed(const char* expression, const char* message, const char* file, uint32_t line);

		inline const char* AssertMessage() { return nullptr; }
		inline const char* AssertMessage(const char* message) { return message; }
	}
}

#if defined(_MSC_VER)
#define QT_BREAKPOINT __debugbreak()
#else
#define QT_BREAKPOINT __builtin_trap()
#endif

#ifdef QT_ENABLE_DIAGNOSTICS
// QT_ASSERT(condition) or QT_ASSERT(condition, "message").
#define QT_ASSERT(expression, ...) \
		do { if (!(expression) && ::Quanta::Detail::AssertFailed(#expression, ::Quanta::Detail::AssertMessage(__VA_ARGS__), __FILE__, __LINE__)) QT_BREAKPOINT; } while (false)
#else
#define QT_ASSERT(...) ((void)0)
#endif