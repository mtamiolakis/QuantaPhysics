#include "qtpch.h"
#include "HeightFieldShapeRef.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	HeightFieldShapeRef::HeightFieldShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: ShapeRefBase(handle, physicsWorld)
	{}

	bool HeightFieldShapeRef::IsValid() const
	{
		return ShapeRefBase::IsValid(ShapeType::HeightField);
	}

	bool HeightFieldShapeRef::IsEdgeActive(int triangle, int edge) const
	{
		QT_ASSERT(edge >= 0 && edge < 3, "Edge out of range");
		return HasTriangle(triangle) && physicsWorld->shapes.Get<HeightField>(handle).IsEdgeActive((uint32_t)triangle, edge);
	}

	float HeightFieldShapeRef::GetActiveEdgeAngle() const
	{
		return IsValid() ? std::acos(physicsWorld->shapes.Get<HeightField>(handle).activeEdgeCosThreshold) : 0.0f;
	}

	int HeightFieldShapeRef::GetCountX() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<HeightField>(handle).countX : 0;
	}

	int HeightFieldShapeRef::GetCountZ() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<HeightField>(handle).countZ : 0;
	}

	Math::Vector3 HeightFieldShapeRef::GetScale() const
	{
		return IsValid() ? physicsWorld->shapes.Get<HeightField>(handle).scale : Math::Vector3::Zero();
	}

	Math::Vector3 HeightFieldShapeRef::GetSample(int x, int z) const
	{
		QT_ASSERT(x >= 0 && x < GetCountX() && z >= 0 && z < GetCountZ(), "Height field sample out of range");
		if (x < 0 || x >= GetCountX() || z < 0 || z >= GetCountZ())
			return Math::Vector3::Zero();

		return physicsWorld->shapes.Get<HeightField>(handle).Sample((uint32_t)x, (uint32_t)z);
	}

	bool HeightFieldShapeRef::IsHole(int cellX, int cellZ) const
	{
		if (!IsValid())
			return false;

		const HeightField& field = physicsWorld->shapes.Get<HeightField>(handle);
		const bool inRange = cellX >= 0 && cellX < (int)field.CellsX() && cellZ >= 0 && cellZ < (int)field.CellsZ();
		QT_ASSERT(inRange, "Height field cell out of range");
		if (!inRange)
			return false;

		return field.IsHole((uint32_t)cellZ * field.CellsX() + (uint32_t)cellX);
	}

	int HeightFieldShapeRef::GetTriangleCount() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<HeightField>(handle).TriangleCount() : 0;
	}

	bool HeightFieldShapeRef::HasTriangle(int triangle) const
	{
		return triangle >= 0 && triangle < GetTriangleCount() && physicsWorld->shapes.Get<HeightField>(handle).HasTriangle((uint32_t)triangle);
	}

	bool HeightFieldShapeRef::GetTriangle(int triangle, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const
	{
		QT_ASSERT(triangle >= 0 && triangle < GetTriangleCount(), "Height field triangle index out of range");
		if (!HasTriangle(triangle))
			return false;

		physicsWorld->shapes.Get<HeightField>(handle).GetTriangle((uint32_t)triangle, a, b, c);
		return true;
	}

	Math::Vector3 HeightFieldShapeRef::GetTriangleNormal(int triangle) const
	{
		QT_ASSERT(triangle >= 0 && triangle < GetTriangleCount(), "Height field triangle index out of range");
		if (!HasTriangle(triangle))
			return Math::Vector3::Zero();

		return physicsWorld->shapes.Get<HeightField>(handle).TriangleNormal((uint32_t)triangle);
	}

	Math::Bounds HeightFieldShapeRef::GetLocalBounds() const
	{
		return IsValid() ? physicsWorld->shapes.Get<HeightField>(handle).localBounds : Math::Bounds();
	}
}