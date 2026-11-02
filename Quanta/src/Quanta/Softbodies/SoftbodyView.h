#pragma once

#include <Quanta/Math/Math.h>

#include <cstddef>
#include <cstdint>

namespace Quanta
{
	// A read-only view of a softbody's data.
	struct SoftbodyView
	{
		// Because particles/constraints may not have data in contiguous memory
		template <typename T>
		struct StridedArrayView
		{
			const T* first = nullptr;
			size_t stride = sizeof(T);
			size_t size = 0;

			StridedArrayView(const T* first, size_t stride, size_t size)
				: first(first), stride(stride), size(size)
			{}

			const T& operator[](size_t i) const
			{
				return *reinterpret_cast<const T*>(reinterpret_cast<const uint8_t*>(first) + i * stride);
			}
		};

		StridedArrayView<Math::Vector3> positions;       // Current (predicted) positions
		StridedArrayView<Math::Vector3> prevPositions;   // At the start of the substep: for the crossing test
		StridedArrayView<Math::Vector3> velocities;

		StridedArrayView<uint32_t> tetrahedra;           // Each one's first index; its four are at [0..3] from there
	};
}