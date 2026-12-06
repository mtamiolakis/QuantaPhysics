#include "qtpch.h"
#include "SoftbodyParticlesShapeRef.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	SoftbodyParticlesShapeRef::SoftbodyParticlesShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: SoftShapeRefBase(handle, physicsWorld)
	{}

	bool SoftbodyParticlesShapeRef::IsValid() const
	{
		return ShapeRefBase::IsValid(ShapeType::SoftbodyParticles);
	}

	bool SoftbodyParticlesShapeRef::AddParticle(uint32_t particle) const
	{
		return AddParticles({ &particle, 1 }) == 1;
	}

	uint32_t SoftbodyParticlesShapeRef::AddParticles(Collections::Span<uint32_t> particles) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodyParticlesShape>(handle).AddParticles(particles, GetBodyView());
		if (count > 0)
			OnEdited();
		return count;
	}

	bool SoftbodyParticlesShapeRef::RemoveParticle(uint32_t particle) const
	{
		return RemoveParticles({ &particle, 1 }) == 1;
	}

	uint32_t SoftbodyParticlesShapeRef::RemoveParticles(Collections::Span<uint32_t> particles) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodyParticlesShape>(handle).RemoveParticles(particles, GetBodyView());
		if (count > 0)
			OnEdited();
		return count;
	}

	const DynamicShapeCore* SoftbodyParticlesShapeRef::GetCore() const
	{
		return IsValid() ? &physicsWorld->shapes.Get<SoftbodyParticlesShape>(handle).core : nullptr;
	}
}
