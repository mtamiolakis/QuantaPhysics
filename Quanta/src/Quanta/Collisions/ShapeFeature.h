#pragma once

#include <cstdint>

namespace Quanta
{
	// The part of a collider's shape a query hit, a contact touched or a trigger holds.
	enum class ShapeFeature : uint8_t
	{
		Convex,         // A convex shape, with no element
		Triangle,       // A triangle of a mesh or height field
		SoftParticle,   // A particle of a softbody
		SoftSegment,    // A segment between two particles of a softbody
		SoftTriangle,   // A triangle between three particles of a softbody
	};
}