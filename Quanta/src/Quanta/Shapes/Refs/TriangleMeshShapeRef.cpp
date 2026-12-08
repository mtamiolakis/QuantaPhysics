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

	bool TriangleMeshShapeRef::IsEdgeActive(uint32_t triangle, int edge) const
	{
		if (!IsValid())
			return false;

		QT_ASSERT(triangle < GetTriangleCount() && edge >= 0 && edge < 3, "Triangle or edge out of range");
		return physicsWorld->shapes.Get<TriangleMesh>(handle).IsEdgeActive(triangle, edge);
	}

	float TriangleMeshShapeRef::GetActiveEdgeAngle() const
	{
		return IsValid() ? std::acos(physicsWorld->shapes.Get<TriangleMesh>(handle).activeEdgeCosThreshold) : 0.0f;
	}

	uint32_t TriangleMeshShapeRef::GetVertexCount() const
	{
		return IsValid() ? (uint32_t)physicsWorld->shapes.Get<TriangleMesh>(handle).vertices.size() : 0;
	}

	uint32_t TriangleMeshShapeRef::GetTriangleCount() const
	{
		return IsValid() ? physicsWorld->shapes.Get<TriangleMesh>(handle).TriangleCount() : 0;
	}

	Math::Vector3 TriangleMeshShapeRef::GetVertex(uint32_t index) const
	{
		QT_ASSERT(index < GetVertexCount(), "Triangle mesh vertex index out of range");
		if (index >= GetVertexCount())
			return Math::Vector3::Zero();

		return physicsWorld->shapes.Get<TriangleMesh>(handle).vertices[index];
	}

	bool TriangleMeshShapeRef::GetTriangle(uint32_t triangle, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const
	{
		QT_ASSERT(triangle < GetTriangleCount(), "Triangle mesh triangle index out of range");
		if (triangle >= GetTriangleCount())
			return false;

		physicsWorld->shapes.Get<TriangleMesh>(handle).GetTriangle(triangle, a, b, c);
		return true;
	}

	bool TriangleMeshShapeRef::GetTriangleIndices(uint32_t triangle, uint32_t& i0, uint32_t& i1, uint32_t& i2) const
	{
		QT_ASSERT(triangle < GetTriangleCount(), "Triangle mesh triangle index out of range");
		if (triangle >= GetTriangleCount())
			return false;

		physicsWorld->shapes.Get<TriangleMesh>(handle).TriangleVertices(triangle, i0, i1, i2);
		return true;
	}

	Math::Vector3 TriangleMeshShapeRef::GetTriangleNormal(uint32_t triangle) const
	{
		QT_ASSERT(triangle < GetTriangleCount(), "Triangle mesh triangle index out of range");
		if (triangle >= GetTriangleCount())
			return Math::Vector3::Zero();

		return physicsWorld->shapes.Get<TriangleMesh>(handle).normals[triangle];
	}

	Math::Bounds TriangleMeshShapeRef::GetLocalBounds() const
	{
		return IsValid() ? physicsWorld->shapes.Get<TriangleMesh>(handle).localBounds : Math::Bounds();
	}
}