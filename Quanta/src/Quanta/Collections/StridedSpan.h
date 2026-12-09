#pragma once

#include <Quanta/Platform.h>
#include <Quanta/Diagnostics/Assert.h>

#include <cstdint>
#include <iterator>

namespace Quanta::Collections
{
	/**
	 * @brief A read-only view of elements placed `stride` bytes apart.
	 *
	 * It doesn't own the elements, so they must outlive it. Spans the world returns are valid until the world changes.
	 * @ingroup World
	 */
	template <typename T>
	struct StridedSpan
	{
		const T* data = nullptr;	///< The first element.
		int stride = sizeof(T);		///< The distance between elements, in bytes.
		int count = 0;				///< The number of elements.

		/** @brief Creates an empty span. */
		StridedSpan() = default;

		/**
		 * @brief Creates a span over elements placed `stride` bytes apart.
		 * @param data The first element.
		 * @param stride The distance between elements, in bytes.
		 * @param count The number of elements.
		 */
		StridedSpan(const T* data, const int stride, const int count) : data(data), stride(stride), count(count) {}

		/** @brief Gets the number of elements. */
		int Size() const { return count; }

		/** @brief Returns `true` if there are no elements, `false` otherwise. */
		bool IsEmpty() const { return count == 0; }

		/** @brief Returns `true` if the elements are packed, so `data` can be read as a plain array, `false` otherwise. */
		bool IsContiguous() const { return stride == (int)sizeof(T); }

		/**
		 * @brief Gets an element.
		 * @param i The element's index.
		 * @return The element.
		 * @pre `i` is in `[0, Size())`.
		 */
		const T& operator[](const int i) const
		{
			QT_ASSERT(i >= 0 && i < count, "StridedSpan index out of range");
			return *reinterpret_cast<const T*>(reinterpret_cast<const uint8_t*>(data) + (size_t)i * stride);
		}

		/** @brief Steps through the elements, for range-based for loops. */
		struct Iterator
		{
			using iterator_category = std::forward_iterator_tag;
			using value_type = T;
			using difference_type = std::ptrdiff_t;
			using pointer = const T*;
			using reference = const T&;

			const uint8_t* ptr;
			int stride;

			const T& operator*() const { return *reinterpret_cast<const T*>(ptr); }
			const T* operator->() const { return reinterpret_cast<const T*>(ptr); }
			Iterator& operator++() { ptr += stride; return *this; }
			Iterator operator++(int) { Iterator old = *this; ptr += stride; return old; }
			bool operator==(const Iterator& other) const { return ptr == other.ptr; }
			bool operator!=(const Iterator& other) const { return ptr != other.ptr; }
		};

		/** @brief Gets the start, for range-based for loops. */
		Iterator begin() const { return { reinterpret_cast<const uint8_t*>(data), stride }; }

		/** @brief Gets the end, for range-based for loops. */
		Iterator end() const { return { reinterpret_cast<const uint8_t*>(data) + (size_t)count * stride, stride }; }
	};
}