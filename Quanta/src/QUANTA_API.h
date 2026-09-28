#pragma once

#ifdef QT_PLATFORM_WINDOWS
	#ifdef QT_BUILD_DLL
		#define QUANTA_API __declspec(dllexport)
	#else
		#define QUANTA_API __declspec(dllimport)
	#endif
#else
	
#endif
