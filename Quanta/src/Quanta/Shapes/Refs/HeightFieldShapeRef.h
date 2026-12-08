#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Math/Math.h>

#include <cstdint>

namespace Quanta
{
	// Read-only. Triangle t is cell t / 2. Holes have no triangles.
	class QUANTA_API HeightFieldShapeRef : public ShapeRefBase
	{
	public:
		HeightFieldShapeRef() = default;
		HeightFieldShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		// Whether the triangle's edge can push bodies along its own normal.
		// Inactive edges (flat or concave seams) push along the face normal, to avoid ghost bumps.
		bool IsEdgeActive(int triangle, int edge) const;

		// Convex edges that bend more than this angle (radians) are active.
		float GetActiveEdgeAngle() const;

		// Samples along x and z.
		int GetCountX() const;
		int GetCountZ() const;

		Math::Vector3 GetScale() const;

		// The sample's local position, height scaled.
		Math::Vector3 GetSample(int x, int z) const;

		// Cells are (countX - 1) * (countZ - 1).
		bool IsHole(int cellX, int cellZ) const;

		int GetTriangleCount() const;

		// False for holes and out of range triangles.
		bool HasTriangle(int triangle) const;

		// Local space, counter-clockwise from above. False for holes.
		bool GetTriangle(int triangle, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const;

		// Unit, up out of the front face, in local space. Zero for holes.
		Math::Vector3 GetTriangleNormal(int triangle) const;

		Math::Bounds GetLocalBounds() const;
	};
}