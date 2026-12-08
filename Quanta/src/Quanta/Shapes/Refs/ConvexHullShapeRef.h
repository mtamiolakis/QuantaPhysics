#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Math/Math.h>

namespace Quanta
{
	class QUANTA_API ConvexHullShapeRef : public ShapeRefBase
	{
	public:
		ConvexHullShapeRef() = default;
		ConvexHullShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		int GetVertexCount() const;
		int GetFaceCount() const;
		int GetEdgeCount() const;

		// Local space, around the centre of mass.
		Math::Vector3 GetVertex(int index) const;

		// The number of vertices (same as number of edges) around the face.
		int GetFaceVertexCount(int face) const;

		// Writes the face's vertex indices, counter-clockwise seen from outside, up to 'capacity'.
		// Returns the face's vertex count.
		int GetFaceVertices(int face, int* outIndices, int capacity) const;

		// Unit and outwards, in local space.
		Math::Vector3 GetFaceNormal(int face) const;
	};
}