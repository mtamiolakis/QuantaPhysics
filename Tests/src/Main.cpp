#define DOCTEST_CONFIG_IMPLEMENT
#include <doctest/doctest.h>

#include <Quanta.h>
#include <Quanta/Diagnostics/Version.h>

#include "TestContext.h"

#include <cstdio>

#ifdef _WIN32
#include <crtdbg.h>
#include <cstdlib>
#endif

namespace
{
	// A failed engine assert fails the current test, and the run continues.
	bool TestAssertFunction(const char* expression, const char* message, const char* file, uint32_t line)
	{
		if (QuantaTests::ExpectAsserts::Catch())
			return false;

		FAIL_CHECK(file << "(" << line << "): assert failed: " << expression << (message ? " - " : "") << (message ? message : ""));
		return false;
	}

	// Warnings and errors only: every test makes a world, and each world logs its startup line.
	void TestLogFunction(Quanta::LogLevel level, const char* message)
	{
		if (level == Quanta::LogLevel::Info)
			return;

		std::fprintf(stderr, "[Quanta] %s%s\n", level == Quanta::LogLevel::Warning ? "Warning: " : "Error: ", message);
	}
}

int main(int argc, char** argv)
{
#ifdef _WIN32
	// No dialogs: CRT asserts and errors go to stderr, so the suite can run unattended and in CI.
	_set_error_mode(_OUT_TO_STDERR);
	_set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
	_CrtSetReportMode(_CRT_ASSERT, _CRTDBG_MODE_FILE);
	_CrtSetReportFile(_CRT_ASSERT, _CRTDBG_FILE_STDERR);
	_CrtSetReportMode(_CRT_ERROR, _CRTDBG_MODE_FILE);
	_CrtSetReportFile(_CRT_ERROR, _CRTDBG_FILE_STDERR);

	// Debug builds: leaks are listed when the process exits.
	_CrtSetDbgFlag(_CRTDBG_ALLOC_MEM_DF | _CRTDBG_LEAK_CHECK_DF);
#endif

	if (!Quanta::IsLibraryVersionCompatible())
	{
		std::fprintf(stderr, "Quanta headers %d.%d don't match the library %s\n", QT_VERSION_MAJOR, QT_VERSION_MINOR, Quanta::GetVersionString());
		return 1;
	}

	Quanta::SetAssertFunction(TestAssertFunction);
	Quanta::SetLogFunction(TestLogFunction);

	doctest::Context context(argc, argv);
	return context.run();
}