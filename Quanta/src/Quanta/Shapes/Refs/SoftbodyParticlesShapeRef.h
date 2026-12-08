#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/SoftShapeRefBase.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	// Its elements are its particles: GetParticleCount, with shape particle indices.
	// The first edit turns the default (all particles) into a list: particles the body gains later aren't added.
	class QUANTA_API SoftbodyParticlesShapeRef : public SoftShapeRefBase
	{
	public:
		SoftbodyParticlesShapeRef() = default;
		SoftbodyParticlesShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		// Adds softbody particles, skipping the ones already in the shape. Returns how many were added.
		bool AddParticle(uint32_t softbodyParticleIndex) const;
		uint32_t AddParticles(Collections::Span<uint32_t> softbodyParticleIndices) const;

		// Removes softbody particles (stable across edits, unlike shape indices). Never removes the last one: remove the collider instead.
		// Returns how many were removed.
		bool RemoveParticle(uint32_t softbodyParticleIndex) const;
		uint32_t RemoveParticles(Collections::Span<uint32_t> softbodyParticleIndices) const;

	protected:
		const DynamicShapeCore* GetCore() const override;
	};
}
