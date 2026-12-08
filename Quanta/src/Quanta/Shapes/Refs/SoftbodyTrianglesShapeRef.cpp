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

	int SoftbodyTrianglesShapeRef::GetTriangleCount() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).TriangleCount() : 0;
	}

	bool SoftbodyTrianglesShapeRef::GetTriangleParticles(int triangle, int& shapeParticleIndex0, int& shapeParticleIndex1, int& shapeParticleIndex2) const
	{
		QT_ASSERT(triangle >= 0 && triangle < GetTriangleCount(), "Soft triangle index out of range");
		if (triangle < 0 || triangle >= GetTriangleCount())
			return false;

		uint32_t v0, v1, v2;
		physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).TriangleCorners((uint32_t)triangle, v0, v1, v2);
		shapeParticleIndex0 = (int)v0;
		shapeParticleIndex1 = (int)v1;
		shapeParticleIndex2 = (int)v2;
		return true;
	}

	bool SoftbodyTrianglesShapeRef::AddTriangle(int softbodyParticleIndex0, int softbodyParticleIndex1, int softbodyParticleIndex2) const
	{
		QT_ASSERT(softbodyParticleIndex0 >= 0 && softbodyParticleIndex1 >= 0 && softbodyParticleIndex2 >= 0, "Softbody particle index out of range");
		if (softbodyParticleIndex0 < 0 || softbodyParticleIndex1 < 0 || softbodyParticleIndex2 < 0)
			return false;

		const uint32_t corners[3] = { (uint32_t)softbodyParticleIndex0, (uint32_t)softbodyParticleIndex1, (uint32_t)softbodyParticleIndex2 };
		return AddTriangles({ corners, 3 }) == 1;
	}

	int SoftbodyTrianglesShapeRef::AddTriangles(Collections::Span<uint32_t> softbodyParticleIndexTriples) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).AddTriangles(softbodyParticleIndexTriples, GetBodyView());
		if (count > 0)
			OnEdited();
		return (int)count;
	}

	bool SoftbodyTrianglesShapeRef::RemoveTriangle(int triangle) const
	{
		QT_ASSERT(triangle >= 0, "Soft triangle index out of range");
		if (triangle < 0)
			return false;

		const uint32_t index = (uint32_t)triangle;
		return RemoveTriangles({ &index, 1 }) == 1;
	}

	int SoftbodyTrianglesShapeRef::RemoveTriangles(Collections::Span<uint32_t> triangles) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).RemoveTriangles(triangles, GetBodyView());
		if (count > 0)
			OnEdited();
		return (int)count;
	}

	const DynamicShapeCore* SoftbodyTrianglesShapeRef::GetCore() const
	{
		return IsValid() ? &physicsWorld->shapes.Get<SoftbodyTrianglesShape>(handle).core : nullptr;
	}
}
