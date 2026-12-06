#include "qtpch.h"
#include "SphereShapeRef.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Diagnostics/Validation.h>

namespace Quanta
{
	SphereShapeRef::SphereShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: ShapeRefBase(handle, physicsWorld)
	{}

	bool SphereShapeRef::IsValid() const
	{
		return ShapeRefBase::IsValid(ShapeType::Sphere);
	}

	float SphereShapeRef::GetRadius() const
	{
		return IsValid() ? physicsWorld->shapes.Get<Sphere>(handle).radius : 0.0f;
	}

	void SphereShapeRef::SetRadius(float radius) const
	{
		QT_ASSERT(Validation::IsPositive(radius), "A sphere's radius must be positive");

		if (!IsEditable() || !Validation::IsPositive(radius))
			return;

		physicsWorld->shapes.Get<Sphere>(handle).radius = radius;
		OnEdited();
	}
}