#include "qtpch.h"
#include "SoftShapeRefBase.h"

#include <Quanta/Shapes/DynamicShapeCore.h>
#include <Quanta/PhysicsWorld.h>
#include <Quanta/Diagnostics/Validation.h>

namespace Quanta
{
	SoftbodyHandle SoftShapeRefBase::GetBody() const
	{
		const DynamicShapeCore* core = GetCore();
		return core ? core->body : SoftbodyHandle();
	}

	float SoftShapeRefBase::GetRadius() const
	{
		const DynamicShapeCore* core = GetCore();
		return core ? core->radius : 0.0f;
	}

	void SoftShapeRefBase::SetRadius(float radius) const
	{
		QT_ASSERT(Validation::IsPositive(radius), "A soft shape's contact radius must be positive");

		if (!CanEdit() || !Validation::IsPositive(radius))
			return;

		const SoftbodyView view = GetBodyView();
		physicsWorld->shapes.VisitDynamic(handle, [&](auto& shape) { shape.SetRadius(radius, view); });
		OnEdited();
	}

	bool SoftShapeRefBase::HasSelfCollision() const
	{
		const DynamicShapeCore* core = GetCore();
		return core ? core->selfCollision : false;
	}

	uint32_t SoftShapeRefBase::GetParticleCount() const
	{
		const DynamicShapeCore* core = GetCore();
		return core ? (uint32_t)core->vertices.size() : 0;
	}

	uint32_t SoftShapeRefBase::GetParticle(uint32_t index) const
	{
		const DynamicShapeCore* core = GetCore();
		QT_ASSERT(core == nullptr || index < core->vertices.size(), "Soft shape particle index out of range");
		if (core == nullptr || index >= core->vertices.size())
			return UINT32_MAX;

		return core->vertices[index];
	}

	bool SoftShapeRefBase::CanEdit() const
	{
		return IsEditable() && physicsWorld->softbodies.SoftbodyExists(GetCore()->body);
	}

	SoftbodyView SoftShapeRefBase::GetBodyView() const
	{
		return physicsWorld->softbodies.GetInternalSoftbody(GetCore()->body).GetView();
	}
}
