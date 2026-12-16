#include <QuantaC/qphBase.h>

#include <Quanta.h>

qphVersion qphGetVersion(void)
{
	const Quanta::Version version = Quanta::GetVersion();
	return { version.major, version.minor, version.patch };
}

const char* qphGetVersionString(void)
{
	return Quanta::GetVersionString();
}