#pragma once

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief The type of a shape.
	 * @ingroup Shapes
	 */
	enum class ShapeType : uint16_t
	{
		// Convex Shapes
		Sphere,				///< A sphere.
		Box,				///< A box.
		Capsule,			///< A capsule.
		ConvexHull,			///< A convex hull.

		// Non-Convex
		TriangleMesh,		///< A triangle mesh.
		HeightField,		///< A height field.

		// Softbodies
		SoftbodyParticles,	///< A softbody's particles, as spheres.
		SoftbodySegments,	///< A softbody's segments, as capsules.
		SoftbodyTriangles,	///< A softbody's triangles, with a thickness.
	};
}