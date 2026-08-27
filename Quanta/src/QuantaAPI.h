#pragma once

#if defined(_WIN32) || defined(_WIN64)
	#if defined(QUANTA_BUILDING_DLL)
		#define QUANTA_API __declspec(dllexport)
	#else
		#define QUANTA_API __declspec(dllimport)
	#endif
#else
	#if defined(QUANTA_BUILDING_DLL)
		#define QUANTA_API __attribute__((visibility("default")))
	#else
		#define QUANTA_API
	#endif
#endif