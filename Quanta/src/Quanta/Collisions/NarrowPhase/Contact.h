#pragma once

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>

#include <Quanta/Math/Math.h>

#include <stdint.h>

namespace Quanta
{
	struct ContactManifoldPoint
	{
		Math::Vector3 point; // World space point
		float depth; // Positive when overlaping
		uint16_t featureId; // Which features of the two shapes made this point. Same id across steps mean that these shapes have the same contact.
	};

	// A contact manifold with up to 4 points.
	struct ContactManifold
	{
		Math::Vector3 normal; // World space, from A to B
		ContactManifoldPoint points[4];
		int pointCount;
	};

	struct NonConvexManifoldPoint
	{
		Math::Vector3 point;    // World space, midway between the two surfaces
		Math::Vector3 normal;   // World space, from A to B
		float depth;            // Positive when overlapping
		uint32_t triangle;      // The mesh triangle it's on
		uint16_t featureId;     // Which part of the triangle (TriangleFeature)
	};

	// Same as Contact manifold, but each point has its own normal.
	struct NonConvexManifold
	{
		NonConvexManifoldPoint points[4];
		int pointCount = 0;
	};

	// A contact point
	struct ContactPoint
	{
		Math::Vector3 point; // World Space point (on shape)
		Math::Vector3 normal; // From shape to point.
		float depth; // The penetration dpeth.
	};

	// A contact on a triangle
	struct TriangleContact
	{
		Math::Vector3 point;			// World space (on shape)
		Math::Vector3 normal;           // From the shape towards the triangle
		Math::Vector3 bar;              // Barycentric coords for the point, from the triangle vertices
		float depth;                    // Positive when overlapping, including the surface's thickness
	};

	// Up to three contacts between a triangle and a shape: one per corner when the triangle lies against a face.
	struct TriangleContactManifold
	{
		TriangleContact contacts[3];
		int count = 0;
	};
}