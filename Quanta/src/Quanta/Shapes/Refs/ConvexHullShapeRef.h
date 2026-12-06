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
		int GetEdgeCount() const;   // Full edges: half of the half-edges

		// Local space, around the centre of mass.
		Math::Vector3 GetVertex(int index) const;

		// Unit and outwards, in local space.
		Math::Vector3 GetFaceNormal(int face) const;
	};
}