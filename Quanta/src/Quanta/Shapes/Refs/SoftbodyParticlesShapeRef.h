#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/SoftShapeRefBase.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	/**
	 * @brief Reads and changes a softbody particles shape. See ShapeRefBase and SoftShapeRefBase for how refs work.
	 *
	 * Its elements are its particles, numbered by shape particle index.
	 * @ingroup Shapes
	 */
	class QUANTA_API SoftbodyParticlesShapeRef : public SoftShapeRefBase
	{
	public:
		/** @brief Creates a ref to no shape. Get one from PhysicsWorld::GetSoftbodyParticlesShapeRef. */
		SoftbodyParticlesShapeRef() = default;
		SoftbodyParticlesShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		/**
		 * @brief Adds a particle, unless the shape already has it.
		 * @param softbodyParticleIndex The softbody particle index.
		 * @return `true` if the particle was added, `false` otherwise.
		 */
		bool AddParticle(int softbodyParticleIndex) const;

		/**
		 * @brief Adds particles, skipping the ones the shape already has.
		 * @param softbodyParticleIndices The softbody particle indices.
		 * @return The number of particles added.
		 */
		int AddParticles(Collections::Span<uint32_t> softbodyParticleIndices) const;

		/**
		 * @brief Removes a particle. Never removes the last one: remove the collider instead.
		 * @param shapeParticleIndex The shape particle index.
		 * @return `true` if the particle was removed, `false` otherwise.
		 */
		bool RemoveParticle(int shapeParticleIndex) const;

		/**
		 * @brief Removes particles. Never removes the last one: remove the collider instead.
		 * @param shapeParticleIndices The shape particle indices.
		 * @return The number of particles removed.
		 */
		int RemoveParticles(Collections::Span<uint32_t> shapeParticleIndices) const;

	protected:
		const DynamicShapeCore* GetCore() const override;
	};
}
