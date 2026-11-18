#include <qtpch.h>

#include "Version.h"

#define QT_STRINGIFY_IMPL(x) #x
#define QT_STRINGIFY(x) QT_STRINGIFY_IMPL(x)

namespace Quanta
{
	Version GetVersion()
	{
		return { QT_VERSION_MAJOR, QT_VERSION_MINOR, QT_VERSION_PATCH };
	}

	const char* GetVersionString()
	{
		return QT_STRINGIFY(QT_VERSION_MAJOR) "." QT_STRINGIFY(QT_VERSION_MINOR) "." QT_STRINGIFY(QT_VERSION_PATCH);
	}
}