#pragma once

#include <QUANTA_API.h>

// The version of these headers.
#define QT_VERSION_MAJOR 0
#define QT_VERSION_MINOR 1
#define QT_VERSION_PATCH 0

namespace Quanta
{
	struct Version
	{
		int major;
		int minor;
		int patch;
	};

	// The version of the loaded Quanta library.
	QUANTA_API Version GetVersion();

	// Gets the version as string like: "0.1.0"
	QUANTA_API const char* GetVersionString();

	// True if the loaded library matches the headers this code was compiled with (major and minor equal).
	inline bool IsLibraryVersionCompatible()
	{
		const Version library = GetVersion();
		return library.major == QT_VERSION_MAJOR && library.minor == QT_VERSION_MINOR;
	}
}