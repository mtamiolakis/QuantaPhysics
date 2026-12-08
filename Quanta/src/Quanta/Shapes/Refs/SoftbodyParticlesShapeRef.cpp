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

	bool SoftbodyParticlesShapeRef::AddParticle(int softbodyParticleIndex) const
	{
		QT_ASSERT(softbodyParticleIndex >= 0, "Softbody particle index out of range");
		if (softbodyParticleIndex < 0)
			return false;

		const uint32_t particle = (uint32_t)softbodyParticleIndex;
		return AddParticles({ &particle, 1 }) == 1;
	}

	int SoftbodyParticlesShapeRef::AddParticles(Collections::Span<uint32_t> softbodyParticleIndices) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodyParticlesShape>(handle).AddParticles(softbodyParticleIndices, GetBodyView());
		if (count > 0)
			OnEdited();
		return (int)count;
	}

	bool SoftbodyParticlesShapeRef::RemoveParticle(int softbodyParticleIndex) const
	{
		QT_ASSERT(softbodyParticleIndex >= 0, "Softbody particle index out of range");
		if (softbodyParticleIndex < 0)
			return false;

		const uint32_t particle = (uint32_t)softbodyParticleIndex;
		return RemoveParticles({ &particle, 1 }) == 1;
	}

	int SoftbodyParticlesShapeRef::RemoveParticles(Collections::Span<uint32_t> softbodyParticleIndices) const
	{
		if (!CanEdit())
			return 0;

		const uint32_t count = physicsWorld->shapes.Get<SoftbodyParticlesShape>(handle).RemoveParticles(softbodyParticleIndices, GetBodyView());
		if (count > 0)
			OnEdited();
		return (int)count;
	}

	const DynamicShapeCore* SoftbodyParticlesShapeRef::GetCore() const
	{
		return IsValid() ? &physicsWorld->shapes.Get<SoftbodyParticlesShape>(handle).core : nullptr;
	}
}
