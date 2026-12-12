#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/SoftShapeRefBase.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	/**
	 * @brief Reads and changes a softbody segments shape. See ShapeRefBase and SoftShapeRefBase for how refs work.
	 *
	 * Segment indices are the ones contacts and queries report.
	 * @ingroup Shapes
	 */
	class QUANTA_API SoftbodySegmentsShapeRef : public SoftShapeRefBase
	{
	public:
		/** @brief Creates a ref to no shape. Get one from PhysicsWorld::GetSoftbodySegmentsShapeRef. */
		SoftbodySegmentsShapeRef() = default;
		SoftbodySegmentsShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		/** @brief Gets the number of segments. */
		int GetSegmentCount() const;

		/**
		 * @brief Gets a segment's ends, as shape particle indices for GetParticlePositions.
		 * @param segment The segment.
		 * @param[out] shapeParticleIndex0 The first end.
		 * @param[out] shapeParticleIndex1 The second end.
		 * @return `true` if the segment exists, `false` otherwise.
		 * @pre The segment exists.
		 */
		bool GetSegmentParticles(int segment, int& shapeParticleIndex0, int& shapeParticleIndex1) const;

		/**
		 * @brief Adds a segment between two particles, unless the shape already has it.
		 * @param softbodyParticleIndex0 The first end's softbody particle index.
		 * @param softbodyParticleIndex1 The second end's softbody particle index.
		 * @return `true` if the segment was added, `false` otherwise.
		 */
		bool AddSegment(int softbodyParticleIndex0, int softbodyParticleIndex1) const;

		/**
		 * @brief Adds segments, skipping the ones the shape already has.
		 * @param softbodyParticleIndexPairs 2 softbody particle indices per segment.
		 * @return The number of segments added.
		 */
		int AddSegments(Collections::Span<uint32_t> softbodyParticleIndexPairs) const;

		/**
		 * @brief Removes a segment. Never removes the last one: remove the collider instead.
		 * @param segment The segment.
		 * @return `true` if the segment was removed, `false` otherwise.
		 */
		bool RemoveSegment(int segment) const;

		/**
		 * @brief Removes segments. Never removes the last one: remove the collider instead.
		 * @param segments The segments.
		 * @return The number of segments removed.
		 */
		int RemoveSegments(Collections::Span<uint32_t> segments) const;

	protected:
		const DynamicShapeCore* GetCore() const override;
	};
}
