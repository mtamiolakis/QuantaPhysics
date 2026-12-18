#pragma once

#include <stdint.h>
#include <stdbool.h>

// Exports the C API from QuantaC, and imports it in code using it.
#if defined(_WIN32)
	#if defined(QPH_BUILD_DLL)
		#define QPH_API __declspec(dllexport)
	#else
		#define QPH_API __declspec(dllimport)
	#endif
#else
	#define QPH_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
	#define QPH_EXTERN_C_BEGIN extern "C" {
	#define QPH_EXTERN_C_END }
#else
	#define QPH_EXTERN_C_BEGIN
	#define QPH_EXTERN_C_END
#endif

QPH_EXTERN_C_BEGIN

/** @brief A version number: major, minor and patch. */
typedef struct qphVersion
{
	int32_t major;
	int32_t minor;
	int32_t patch;
} qphVersion;

/** @brief Gets the version of the loaded library. */
QPH_API qphVersion qphGetVersion(void);

/** @brief Gets the version of the loaded library as a string, like "0.9.0". */
QPH_API const char* qphGetVersionString(void);

/** @brief A read-only list of ints. Same layout as Quanta::Collections::Span<int>. */
typedef struct qphInt32Span
{
	const int32_t* data;	///< The first element.
	int32_t count;			///< The number of elements.
} qphInt32Span;

/** @brief A read-only list of unsigned ints. Same layout as Quanta::Collections::Span<uint32_t>. */
typedef struct qphUInt32Span
{
	const uint32_t* data;	///< The first element.
	int32_t count;			///< The number of elements.
} qphUInt32Span;

/** @brief A read-only list of floats. Same layout as Quanta::Collections::Span<float>. */
typedef struct qphFloatSpan
{
	const float* data;		///< The first element.
	int32_t count;			///< The number of elements.
} qphFloatSpan;

QPH_EXTERN_C_END