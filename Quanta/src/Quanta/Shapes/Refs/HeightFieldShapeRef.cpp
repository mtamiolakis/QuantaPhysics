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

	bool HeightFieldShapeRef::IsEdgeActive(uint32_t triangle, int edge) const
	{
		QT_ASSERT(edge >= 0 && edge < 3, "Edge out of range");
		return HasTriangle(triangle) && physicsWorld->shapes.Get<HeightField>(handle).IsEdgeActive(triangle, edge);
	}

	float HeightFieldShapeRef::GetActiveEdgeAngle() const
	{
		return IsValid() ? std::acos(physicsWorld->shapes.Get<HeightField>(handle).activeEdgeCosThreshold) : 0.0f;
	}

	uint32_t HeightFieldShapeRef::GetCountX() const
	{
		return IsValid() ? physicsWorld->shapes.Get<HeightField>(handle).countX : 0;
	}

	uint32_t HeightFieldShapeRef::GetCountZ() const
	{
		return IsValid() ? physicsWorld->shapes.Get<HeightField>(handle).countZ : 0;
	}

	Math::Vector3 HeightFieldShapeRef::GetScale() const
	{
		return IsValid() ? physicsWorld->shapes.Get<HeightField>(handle).scale : Math::Vector3::Zero();
	}

	Math::Vector3 HeightFieldShapeRef::GetSample(uint32_t x, uint32_t z) const
	{
		QT_ASSERT(x < GetCountX() && z < GetCountZ(), "Height field sample out of range");
		if (x >= GetCountX() || z >= GetCountZ())
			return Math::Vector3::Zero();

		return physicsWorld->shapes.Get<HeightField>(handle).Sample(x, z);
	}

	bool HeightFieldShapeRef::IsHole(uint32_t cellX, uint32_t cellZ) const
	{
		if (!IsValid())
			return false;

		const HeightField& field = physicsWorld->shapes.Get<HeightField>(handle);
		QT_ASSERT(cellX < field.CellsX() && cellZ < field.CellsZ(), "Height field cell out of range");
		if (cellX >= field.CellsX() || cellZ >= field.CellsZ())
			return false;

		return field.IsHole(cellZ * field.CellsX() + cellX);
	}

	uint32_t HeightFieldShapeRef::GetTriangleCount() const
	{
		return IsValid() ? physicsWorld->shapes.Get<HeightField>(handle).TriangleCount() : 0;
	}

	bool HeightFieldShapeRef::HasTriangle(uint32_t triangle) const
	{
		return triangle < GetTriangleCount() && physicsWorld->shapes.Get<HeightField>(handle).HasTriangle(triangle);
	}

	bool HeightFieldShapeRef::GetTriangle(uint32_t triangle, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const
	{
		QT_ASSERT(triangle < GetTriangleCount(), "Height field triangle index out of range");
		if (!HasTriangle(triangle))
			return false;

		physicsWorld->shapes.Get<HeightField>(handle).GetTriangle(triangle, a, b, c);
		return true;
	}

	Math::Vector3 HeightFieldShapeRef::GetTriangleNormal(uint32_t triangle) const
	{
		QT_ASSERT(triangle < GetTriangleCount(), "Height field triangle index out of range");
		if (!HasTriangle(triangle))
			return Math::Vector3::Zero();

		return physicsWorld->shapes.Get<HeightField>(handle).TriangleNormal(triangle);
	}

	Math::Bounds HeightFieldShapeRef::GetLocalBounds() const
	{
		return IsValid() ? physicsWorld->shapes.Get<HeightField>(handle).localBounds : Math::Bounds();
	}
}