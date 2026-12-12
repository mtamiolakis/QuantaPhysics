#pragma once

#include <QUANTA_API.h>

/** @brief The major version of these headers. @ingroup World */
#define QT_VERSION_MAJOR 0
/** @brief The minor version of these headers. @ingroup World */
#define QT_VERSION_MINOR 9
/** @brief The patch version of these headers. @ingroup World */
#define QT_VERSION_PATCH 0

namespace Quanta
{
	/**
	 * @brief A version number: major, minor and patch.
	 * @ingroup World
	 */
	struct Version
	{
		int major;	///< The major version.
		int minor;	///< The minor version.
		int patch;	///< The patch version.
	};

	/**
	 * @brief Gets the version of the loaded library, which can differ from the headers' QT_VERSION_MAJOR, QT_VERSION_MINOR and QT_VERSION_PATCH.
	 * @ingroup World
	 */
	QUANTA_API Version GetVersion();

	/**
	 * @brief Gets the version of the loaded library as a string, like `"0.9.0"`.
	 * @ingroup World
	 */
	QUANTA_API const char* GetVersionString();

	/**
	 * @brief Returns `true` if the loaded library matches the headers your code was compiled with, `false` otherwise.
	 *
	 * They match when the major and minor versions are equal. Check it at startup when Quanta is loaded as a shared library.
	 * @ingroup World
	 */
	inline bool IsLibraryVersionCompatible()
	{
		const Version library = GetVersion();
		return library.major == QT_VERSION_MAJOR && library.minor == QT_VERSION_MINOR;
	}
}