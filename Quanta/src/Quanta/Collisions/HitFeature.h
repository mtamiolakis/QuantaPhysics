#pragma once

#include <cstdint>

namespace Quanta
{
	// The part of a collider a query hit or a contact touched.
	enum class HitFeature : uint8_t
	{
		Shape,          // A convex shape, with no element
		Triangle,       // A triangle of a mesh or height field
		SoftParticle,   // A particle of a softbody
		SoftSegment,    // A segment between two particles of a softbody
		SoftTriangle,   // A triangle between three particles of a softbody
	};
}