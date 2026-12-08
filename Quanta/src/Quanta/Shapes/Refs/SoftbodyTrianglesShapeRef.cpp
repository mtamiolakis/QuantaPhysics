#include "qtpch.h"
#include "SoftbodyTrianglesShapeRef.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	SoftbodyTrianglesShapeRef::SoftbodyTrianglesShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: SoftShapeRefBase(handle, physicsWorld)
	{}

	bool SoftbodyTrianglesShapeRef::IsValid() const
	{
		return ShapeRefBase::IsValid(ShapeType::SoftbodyTriangles);
	}

	bool SoftbodyTrianglesShapeRef::IsDoubleSided() const
	{
		return IsValid() ? physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).IsDoubleSided() : false;
	}

	void SoftbodyTrianglesShapeRef::SetDoubleSided(bool doubleSided) const
	{
		if (!IsEditable())
			return;

		physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).SetDoubleSided(doubleSided);
		OnEdited();
	}

	uint32_t SoftbodyTrianglesShapeRef::GetTriangleCount() const
	{
		return IsValid() ? physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).TriangleCount() : 0;
	}

	bool SoftbodyTrianglesShapeRef::GetTriangleParticles(uint32_t triangle, uint32_t& shapeParticleIndex0, uint32_t& shapeParticleIndex1, uint32_t& shapeParticleIndex2) const
	{
		QT_ASSERT(triangle < GetTriangleCount(), "Soft triangle index out of range");
		if (triangle >= GetTriangleCount())
			return false;

		physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).TriangleCorners(triangle, shapeParticleIndex0, shapeParticleIndex1, shapeParticleIndex2);
		return true;
	}

	bool SoftbodyTrianglesShapeRef::AddTriangle(uint32_t softbodyParticleIndex0, uint32_t softbodyParticleIndex1, uint32_t softbodyParticleIndex2) const
	{
		const uint32_t corners[3] = { softbodyParticleIndex0, softbodyParticleIndex1, softbodyParticleIndex2 };
		return AddTriangles({ corners, 3 }) == 1;
	}

	uint32_t SoftbodyTrianglesShapeRef::AddTriangles(Collections::Span<uint32_t> softbodyParticleIndexTriples) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).AddTriangles(softbodyParticleIndexTriples, GetBodyView());
		if (count > 0)
			OnEdited();
		return count;
	}

	bool SoftbodyTrianglesShapeRef::RemoveTriangle(uint32_t triangle) const
	{
		return RemoveTriangles({ &triangle, 1 }) == 1;
	}

	uint32_t SoftbodyTrianglesShapeRef::RemoveTriangles(Collections::Span<uint32_t> triangles) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).RemoveTriangles(triangles, GetBodyView());
		if (count > 0)
			OnEdited();
		return count;
	}

	const DynamicShapeCore* SoftbodyTrianglesShapeRef::GetCore() const
	{
		return IsValid() ? &physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).core : nullptr;
	}
}
