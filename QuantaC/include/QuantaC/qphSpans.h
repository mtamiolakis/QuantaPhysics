#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>

QPH_EXTERN_C_BEGIN

// Read-only lists of built-in and math types. Spans of handles live next to their handle type.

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

/** @brief A read-only list of bytes. Same layout as Quanta::Collections::Span<uint8_t>. */
typedef struct qphUInt8Span
{
	const uint8_t* data;	///< The first element.
	int32_t count;			///< The number of elements.
} qphUInt8Span;

/** @brief A read-only list of Vector3s. Same layout as Quanta::Collections::Span<Vector3>. */
typedef struct qphVec3Span
{
	const qphVec3* data;	///< The first element.
	int32_t count;			///< The number of elements.
} qphVec3Span;

/** @brief A read-only list of Vector3s placed `stride` bytes apart. Same layout as Quanta::Collections::StridedSpan<Vector3>. */
typedef struct qphVec3StridedSpan
{
	const qphVec3* data;	///< The first element.
	int32_t stride;			///< The distance between elements, in bytes.
	int32_t count;			///< The number of elements.
} qphVec3StridedSpan;

QPH_EXTERN_C_END
