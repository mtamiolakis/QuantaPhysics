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

	uint32_t SoftbodySegmentsShapeRef::GetSegmentCount() const
	{
		return IsValid() ? physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).SegmentCount() : 0;
	}

	bool SoftbodySegmentsShapeRef::GetSegmentParticles(uint32_t segment, uint32_t& shapeParticleIndex0, uint32_t& shapeParticleIndex1) const
	{
		QT_ASSERT(segment < GetSegmentCount(), "Soft segment index out of range");
		if (segment >= GetSegmentCount())
			return false;

		physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).SegmentEnds(segment, shapeParticleIndex0, shapeParticleIndex1);
		return true;
	}

	bool SoftbodySegmentsShapeRef::AddSegment(uint32_t softbodyParticleIndex0, uint32_t softbodyParticleIndex1) const
	{
		const uint32_t pair[2] = { softbodyParticleIndex0, softbodyParticleIndex1 };
		return AddSegments({ pair, 2 }) == 1;
	}

	uint32_t SoftbodySegmentsShapeRef::AddSegments(Collections::Span<uint32_t> softbodyParticleIndexPairs) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).AddSegments(softbodyParticleIndexPairs, GetBodyView());
		if (count > 0)
			OnEdited();
		return count;
	}

	bool SoftbodySegmentsShapeRef::RemoveSegment(uint32_t segment) const
	{
		return RemoveSegments({ &segment, 1 }) == 1;
	}

	uint32_t SoftbodySegmentsShapeRef::RemoveSegments(Collections::Span<uint32_t> segments) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).RemoveSegments(segments, GetBodyView());
		if (count > 0)
			OnEdited();
		return count;
	}

	const DynamicShapeCore* SoftbodySegmentsShapeRef::GetCore() const
	{
		return IsValid() ? &physicsWorld->shapes.Get<SoftbodySegmentsShape>(handle).core : nullptr;
	}
}
