#pragma once

// Exports the API from a shared build, and imports it in code using one. Empty in static builds.
#if defined(QT_SHARED)
	#if defined(QT_PLATFORM_WINDOWS)
		#ifdef QT_BUILD_DLL
			#define QUANTA_API __declspec(dllexport)
		#else
			#define QUANTA_API __declspec(dllimport)
		#endif
	#else
		#define QUANTA_API __attribute__((visibility("default")))
	#endif
#else
	#define QUANTA_API
#endif
