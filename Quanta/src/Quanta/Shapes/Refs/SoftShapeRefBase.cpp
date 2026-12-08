#include "qtpch.h"
#include "SoftShapeRefBase.h"

#include <Quanta/Shapes/DynamicShapeCore.h>
#include <Quanta/PhysicsWorld.h>
#include <Quanta/Diagnostics/Validation.h>

namespace Quanta
{
	SoftbodyHandle SoftShapeRefBase::GetSoftbody() const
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

	int SoftShapeRefBase::GetParticleCount() const
	{
		const DynamicShapeCore* core = GetCore();
		return core ? (int)core->vertices.size() : 0;
	}

	int SoftShapeRefBase::ToSoftbodyParticleIndex(int shapeParticleIndex) const
	{
		const DynamicShapeCore* core = GetCore();
		const bool inRange = core != nullptr && shapeParticleIndex >= 0 && shapeParticleIndex < (int)core->vertices.size();
		QT_ASSERT(core == nullptr || inRange, "Soft shape particle index out of range");
		if (!inRange)
			return -1;

		return (int)core->vertices[shapeParticleIndex];
	}

	int SoftShapeRefBase::FromSoftbodyParticleIndex(int softbodyParticleIndex) const
	{
		const DynamicShapeCore* core = GetCore();
		if (core == nullptr || softbodyParticleIndex < 0)
			return -1;

		for (size_t i = 0; i < core->vertices.size(); i++)
			if (core->vertices[i] == (uint32_t)softbodyParticleIndex)
				return (int)i;

		return -1;
	}

	Math::Vector3 SoftShapeRefBase::GetParticlePosition(int shapeParticleIndex) const
	{
		const int particle = ToSoftbodyParticleIndex(shapeParticleIndex);   // Asserts the range, -1 when invalid
		if (particle < 0 || !physicsWorld->softbodies.SoftbodyExists(GetCore()->body))
			return Math::Vector3::Zero();

		return GetBodyView().positions[particle];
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
