#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/SoftShapeRefBase.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	// Segment indices are the ones contacts and queries report.
	// The first edit turns the default (consecutive particles) into a list.
	class QUANTA_API SoftbodySegmentsShapeRef : public SoftShapeRefBase
	{
	public:
		SoftbodySegmentsShapeRef() = default;
		SoftbodySegmentsShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		uint32_t GetSegmentCount() const;

		// The shape particle indices of a segment's ends: index GetParticlePositions() with them.
		bool GetSegmentParticles(uint32_t segment, uint32_t& shapeParticleIndex0, uint32_t& shapeParticleIndex1) const;

		// Adds segments between softbody particles, 2 per segment, skipping ones already in the shape. Returns how many were added.
		bool AddSegment(uint32_t softbodyParticleIndex0, uint32_t softbodyParticleIndex1) const;
		uint32_t AddSegments(Collections::Span<uint32_t> softbodyParticleIndexPairs) const;

		// Removes segments by their index in the shape. Never removes the last one: remove the collider instead. Returns how many were removed.
		bool RemoveSegment(uint32_t segment) const;
		uint32_t RemoveSegments(Collections::Span<uint32_t> segments) const;

	protected:
		const DynamicShapeCore* GetCore() const override;
	};
}
