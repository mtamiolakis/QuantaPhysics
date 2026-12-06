#pragma once

#include <Quanta/Platform.h>
#include <Quanta/Diagnostics/Assert.h>

#include <vector>

namespace Quanta::Collections
{
	// A read-only view of 'count' elements.
	template <typename T>
	struct Span
	{
		const T* data = nullptr;
		int count = 0;

		Span() = default;
		Span(const T* data, const int count) : data(data), count(count) {}
		Span(const std::vector<T>& v) : data(v.data()), count((int)v.size()) {}

		int Size() const { return count; }
		bool IsEmpty() const { return count == 0; }

		const T& operator[](const int i) const
		{
			QT_ASSERT(i >= 0 && i < count, "Span index out of range");
			return data[i];
		}

		const T* begin() const { return data; }
		const T* end() const { return data + count; }
	};
}