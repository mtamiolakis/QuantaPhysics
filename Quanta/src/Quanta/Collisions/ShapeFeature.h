#pragma once

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief The part of a collider's shape that a query hit, a contact touched or a trigger holds.
	 * @ingroup Events
	 */
	enum class ShapeFeature : uint8_t
	{
		Convex,			///< A convex shape, which has no elements.
		Triangle,		///< A triangle of a mesh or height field.
		SoftParticle,	///< A particle of a softbody.
		SoftSegment,	///< A segment between two particles of a softbody.
		SoftTriangle,	///< A triangle between three particles of a softbody.
	};
}