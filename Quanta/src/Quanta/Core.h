#pragma once

#ifdef QT_PLATFORM_WINDOWS
	#ifdef QT_BUILD_DLLS
		#define QUANTA_API __declspec(dllexport)
	#endif
		#define QUANTA_API __declspec(dllimport)
	#else


#endif