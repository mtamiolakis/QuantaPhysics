#pragma once

#include <Quanta/Platform.h>
#include <Quanta/Diagnostics/Assert.h>

#include <cstdint>
#include <iterator>

namespace Quanta::Collections
{
	// A read-only view of elements that are placed 'stride' bytes apart.
	template <typename T>
	struct StridedSpan
	{
		const T* data = nullptr;
		int stride = sizeof(T);
		int count = 0;

		StridedSpan() = default;
		StridedSpan(const T* data, const int stride, const int count) : data(data), stride(stride), count(count) {}

		int Size() const { return count; }
		bool IsEmpty() const { return count == 0; }

		// True when the elements are packed, so data can be read as a plain array.
		bool IsContiguous() const { return stride == (int)sizeof(T); }

		const T& operator[](const int i) const
		{
			QT_ASSERT(i >= 0 && i < count, "StridedSpan index out of range");
			return *reinterpret_cast<const T*>(reinterpret_cast<const uint8_t*>(data) + (size_t)i * stride);
		}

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

		Iterator begin() const { return { reinterpret_cast<const uint8_t*>(data), stride }; }
		Iterator end() const { return { reinterpret_cast<const uint8_t*>(data) + (size_t)count * stride, stride }; }
	};
}