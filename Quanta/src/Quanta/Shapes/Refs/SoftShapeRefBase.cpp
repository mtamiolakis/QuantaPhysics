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

	uint32_t SoftShapeRefBase::ToSoftbodyParticleIndex(uint32_t shapeParticleIndex) const
	{
		const DynamicShapeCore* core = GetCore();
		QT_ASSERT(core == nullptr || shapeParticleIndex < core->vertices.size(), "Soft shape particle index out of range");
		if (core == nullptr || shapeParticleIndex >= core->vertices.size())
			return UINT32_MAX;

		return core->vertices[shapeParticleIndex];
	}

	uint32_t SoftShapeRefBase::FromSoftbodyParticleIndex(uint32_t softbodyParticleIndex) const
	{
		const DynamicShapeCore* core = GetCore();
		if (core == nullptr)
			return UINT32_MAX;

		for (uint32_t i = 0; i < (uint32_t)core->vertices.size(); i++)
			if (core->vertices[i] == softbodyParticleIndex)
				return i;

		return UINT32_MAX;
	}

	Math::Vector3 SoftShapeRefBase::GetParticlePosition(uint32_t shapeParticleIndex) const
	{
		const uint32_t particle = ToSoftbodyParticleIndex(shapeParticleIndex);   // Asserts the range, UINT32_MAX when invalid
		if (particle == UINT32_MAX || !physicsWorld->softbodies.SoftbodyExists(GetCore()->body))
			return Math::Vector3::Zero();

		return GetBodyView().positions[(int)particle];
	}

	Collections::Span<Math::Vector3> SoftShapeRefBase::GetParticlePositions() const
	{
		const DynamicShapeCore* core = GetCore();
		return core ? Collections::Span<Math::Vector3>(core->packed) : Collections::Span<Math::Vector3>();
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
