#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Math/Math.h>

#include <cstdint>

namespace Quanta
{
	// Read-only: degenerate triangles were dropped at build, so indices are the mesh's, not the description's.
	class QUANTA_API TriangleMeshShapeRef : public ShapeRefBase
	{
	public:
		TriangleMeshShapeRef() = default;
		TriangleMeshShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		// Whether the triangle's edge can push bodies along its own normal.
		// Inactive edges (flat or concave seams) push along the face normal, to avoid ghost bumps.
		bool IsEdgeActive(uint32_t triangle, int edge) const;

		// Convex edges that bend more than this angle (radians) are active.
		float GetActiveEdgeAngle() const;

		uint32_t GetVertexCount() const;
		uint32_t GetTriangleCount() const;

		// Local space.
		Math::Vector3 GetVertex(uint32_t index) const;

		// Local space, counter-clockwise seen from the front face.
		bool GetTriangle(uint32_t triangle, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const;
		bool GetTriangleIndices(uint32_t triangle, uint32_t& i0, uint32_t& i1, uint32_t& i2) const;

		// Unit, out of the front face, in local space.
		Math::Vector3 GetTriangleNormal(uint32_t triangle) const;

		Math::Bounds GetLocalBounds() const;
	};
}