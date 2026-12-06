#include "qtpch.h"
#include "ConvexHullShapeRef.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	ConvexHullShapeRef::ConvexHullShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: ShapeRefBase(handle, physicsWorld)
	{}

	bool ConvexHullShapeRef::IsValid() const
	{
		return ShapeRefBase::IsValid(ShapeType::ConvexHull);
	}

	int ConvexHullShapeRef::GetVertexCount() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<ConvexHull>(handle).vertices.size() : 0;
	}

	int ConvexHullShapeRef::GetFaceCount() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<ConvexHull>(handle).planes.size() : 0;
	}

	int ConvexHullShapeRef::GetEdgeCount() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<ConvexHull>(handle).edges.size() / 2 : 0;
	}

	Math::Vector3 ConvexHullShapeRef::GetVertex(int index) const
	{
		QT_ASSERT(index >= 0 && index < GetVertexCount(), "Hull vertex index out of range");
		return IsValid() ? physicsWorld->shapes.Get<ConvexHull>(handle).vertices[index] : Math::Vector3::Zero();
	}

	Math::Vector3 ConvexHullShapeRef::GetFaceNormal(int face) const
	{
		QT_ASSERT(face >= 0 && face < GetFaceCount(), "Hull face index out of range");
		return IsValid() ? physicsWorld->shapes.Get<ConvexHull>(handle).planes[face].normal : Math::Vector3::Zero();
	}
}