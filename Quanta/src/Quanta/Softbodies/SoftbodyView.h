#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collections/StridedSpan.h>

#include <cstddef>
#include <cstdint>

namespace Quanta
{
	// A read-only view of a softbody's data.
	struct SoftbodyView
	{
		Collections::StridedSpan<Math::Vector3> positions;       // Current (predicted) positions
		Collections::StridedSpan<Math::Vector3> prevPositions;   // At the start of the substep: for the crossing test
		Collections::StridedSpan<Math::Vector3> velocities;

		Collections::StridedSpan<uint32_t> tetrahedra;           // Each one's first index; its four are at [0..3] from there
	};
}