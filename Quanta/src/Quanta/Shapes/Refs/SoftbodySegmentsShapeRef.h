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

		int GetSegmentCount() const;

		// The shape particle indices of a segment's ends: index GetParticlePositions() with them.
		bool GetSegmentParticles(int segment, int& shapeParticleIndex0, int& shapeParticleIndex1) const;

		// Adds segments between softbody particles, 2 per segment, skipping ones already in the shape. Returns how many were added.
		bool AddSegment(int softbodyParticleIndex0, int softbodyParticleIndex1) const;
		int AddSegments(Collections::Span<uint32_t> softbodyParticleIndexPairs) const;

		// Removes segments by their index in the shape. Never removes the last one: remove the collider instead. Returns how many were removed.
		bool RemoveSegment(int segment) const;
		int RemoveSegments(Collections::Span<uint32_t> segments) const;

	protected:
		const DynamicShapeCore* GetCore() const override;
	};
}
