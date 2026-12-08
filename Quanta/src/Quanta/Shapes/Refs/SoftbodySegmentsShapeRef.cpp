#include "qtpch.h"
#include "SoftbodySegmentsShapeRef.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	SoftbodySegmentsShapeRef::SoftbodySegmentsShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: SoftShapeRefBase(handle, physicsWorld)
	{}

	bool SoftbodySegmentsShapeRef::IsValid() const
	{
		return ShapeRefBase::IsValid(ShapeType::SoftbodySegments);
	}

	int SoftbodySegmentsShapeRef::GetSegmentCount() const
	{
		return IsValid() ? (int)physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).SegmentCount() : 0;
	}

	bool SoftbodySegmentsShapeRef::GetSegmentParticles(int segment, int& shapeParticleIndex0, int& shapeParticleIndex1) const
	{
		QT_ASSERT(segment >= 0 && segment < GetSegmentCount(), "Soft segment index out of range");
		if (segment < 0 || segment >= GetSegmentCount())
			return false;

		uint32_t v0, v1;
		physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).SegmentEnds((uint32_t)segment, v0, v1);
		shapeParticleIndex0 = (int)v0;
		shapeParticleIndex1 = (int)v1;
		return true;
	}

	bool SoftbodySegmentsShapeRef::AddSegment(int softbodyParticleIndex0, int softbodyParticleIndex1) const
	{
		QT_ASSERT(softbodyParticleIndex0 >= 0 && softbodyParticleIndex1 >= 0, "Softbody particle index out of range");
		if (softbodyParticleIndex0 < 0 || softbodyParticleIndex1 < 0)
			return false;

		const uint32_t pair[2] = { (uint32_t)softbodyParticleIndex0, (uint32_t)softbodyParticleIndex1 };
		return AddSegments({ pair, 2 }) == 1;
	}

	int SoftbodySegmentsShapeRef::AddSegments(Collections::Span<uint32_t> softbodyParticleIndexPairs) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).AddSegments(softbodyParticleIndexPairs, GetBodyView());
		if (count > 0)
			OnEdited();
		return (int)count;
	}

	bool SoftbodySegmentsShapeRef::RemoveSegment(int segment) const
	{
		QT_ASSERT(segment >= 0, "Soft segment index out of range");
		if (segment < 0)
			return false;

		const uint32_t index = (uint32_t)segment;
		return RemoveSegments({ &index, 1 }) == 1;
	}

	int SoftbodySegmentsShapeRef::RemoveSegments(Collections::Span<uint32_t> segments) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).RemoveSegments(segments, GetBodyView());
		if (count > 0)
			OnEdited();
		return (int)count;
	}

	const DynamicShapeCore* SoftbodySegmentsShapeRef::GetCore() const
	{
		return IsValid() ? &physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).core : nullptr;
	}
}
