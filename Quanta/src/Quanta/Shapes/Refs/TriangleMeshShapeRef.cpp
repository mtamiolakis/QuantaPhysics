#include "qtpch.h"
#include "TriangleMeshShapeRef.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	TriangleMeshShapeRef::TriangleMeshShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: ShapeRefBase(handle, physicsWorld)
	{}

	bool TriangleMeshShapeRef::IsValid() const
	{
		return ShapeRefBase::IsValid(ShapeType::TriangleMesh);
	}

	bool TriangleMeshShapeRef::IsEdgeActive(int triangle, int edge) const
	{
		if (!IsValid())
			return false;

		QT_ASSERT(triangle >= 0 && triangle < GetTriangleCount() && edge >= 0 && edge < 3, "Triangle or edge out of range");
		return physicsWorld->shapes.Get<TriangleMesh>(handle).IsEdgeActive((uint32_t)triangle, edge);
	}

	float TriangleMeshShapeRef::GetActiveEdgeAngle() const
	{
		return IsValid() ? std::acos(physicsWorld->shapes.Get<TriangleMesh>(handle).activeEdgeCosThreshold) : 0.0f;
	}

	int TriangleMeshShapeRef::GetVertexCount() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<TriangleMesh>(handle).vertices.size() : 0;
	}

	int TriangleMeshShapeRef::GetTriangleCount() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<TriangleMesh>(handle).TriangleCount() : 0;
	}

	Math::Vector3 TriangleMeshShapeRef::GetVertex(int index) const
	{
		QT_ASSERT(index >= 0 && index < GetVertexCount(), "Triangle mesh vertex index out of range");
		if (index < 0 || index >= GetVertexCount())
			return Math::Vector3::Zero();

		return physicsWorld->shapes.Get<TriangleMesh>(handle).vertices[index];
	}

	bool TriangleMeshShapeRef::GetTriangle(int triangle, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const
	{
		QT_ASSERT(triangle >= 0 && triangle < GetTriangleCount(), "Triangle mesh triangle index out of range");
		if (triangle < 0 || triangle >= GetTriangleCount())
			return false;

		physicsWorld->shapes.Get<TriangleMesh>(handle).GetTriangle((uint32_t)triangle, a, b, c);
		return true;
	}

	bool TriangleMeshShapeRef::GetTriangleVertices(int triangle, int& vertexIndex0, int& vertexIndex1, int& vertexIndex2) const
	{
		QT_ASSERT(triangle >= 0 && triangle < GetTriangleCount(), "Triangle mesh triangle index out of range");
		if (triangle < 0 || triangle >= GetTriangleCount())
			return false;

		uint32_t v0, v1, v2;
		physicsWorld->shapes.Get<TriangleMesh>(handle).TriangleVertices((uint32_t)triangle, v0, v1, v2);
		vertexIndex0 = (int)v0;
		vertexIndex1 = (int)v1;
		vertexIndex2 = (int)v2;
		return true;
	}

	Math::Vector3 TriangleMeshShapeRef::GetTriangleNormal(int triangle) const
	{
		QT_ASSERT(triangle >= 0 && triangle < GetTriangleCount(), "Triangle mesh triangle index out of range");
		if (triangle < 0 || triangle >= GetTriangleCount())
			return Math::Vector3::Zero();

		return physicsWorld->shapes.Get<TriangleMesh>(handle).normals[triangle];
	}

	Math::Bounds TriangleMeshShapeRef::GetLocalBounds() const
	{
		return IsValid() ? physicsWorld->shapes.Get<TriangleMesh>(handle).localBounds : Math::Bounds();
	}
}