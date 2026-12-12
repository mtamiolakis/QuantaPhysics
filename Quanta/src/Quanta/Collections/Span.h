#pragma once

#include <Quanta/Platform.h>
#include <Quanta/Diagnostics/Assert.h>

#include <vector>

namespace Quanta::Collections
{
	/**
	 * @brief A read-only view of elements stored somewhere else.
	 *
	 * It doesn't own the elements, so they must outlive it. Spans the world returns are valid until the world changes.
	 * @ingroup World
	 */
	template <typename T>
	struct Span
	{
		const T* data = nullptr;	///< The first element.
		int count = 0;				///< The number of elements.

		/** @brief Creates an empty span. */
		Span() = default;

		/**
		 * @brief Creates a span over an array.
		 * @param data The first element.
		 * @param count The number of elements.
		 */
		Span(const T* data, const int count) : data(data), count(count) {}

		/**
		 * @brief Creates a span over a vector's elements.
		 * @param v The vector.
		 */
		Span(const std::vector<T>& v) : data(v.data()), count((int)v.size()) {}

		/** @brief Gets the number of elements. */
		int Size() const { return count; }

		/** @brief Returns `true` if there are no elements, `false` otherwise. */
		bool IsEmpty() const { return count == 0; }

		/**
		 * @brief Gets an element.
		 * @param i The element's index.
		 * @return The element.
		 * @pre `i` is in `[0, Size())`.
		 */
		const T& operator[](const int i) const
		{
			QT_ASSERT(i >= 0 && i < count, "Span index out of range");
			return data[i];
		}

		/** @brief Gets the start, for range-based for loops. */
		const T* begin() const { return data; }

		/** @brief Gets the end, for range-based for loops. */
		const T* end() const { return data + count; }
	};
}