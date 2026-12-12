#include "qtpch.h"
#include "ForceFieldRef.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Diagnostics/Validation.h>

namespace Quanta
{
	namespace
	{
		bool IsValidRegion(const FieldRegion& region)
		{
			const FieldRegion::Type type = region.GetType();
			return type <= FieldRegion::Type::Box && Validation::IsValidPose(region.GetPose()) &&
				(type != FieldRegion::Type::Sphere || Validation::IsPositive(region.GetRadius())) &&
				(type != FieldRegion::Type::Box || Validation::IsPositive(region.GetExtents()));
		}

		bool IsValidEffect(const FieldEffect& effect)
		{
			const FluidFlow& flow = effect.flow;
			const bool validFlow = effect.type != FieldEffect::Type::Fluid ||
				(Validation::IsFinite(flow.velocity) && Validation::IsNonNegative(flow.density) && Validation::IsNonNegative(flow.drag) &&
					Validation::IsFinite(flow.lift) && Validation::IsPositive(flow.maxSpeed) && Validation::IsNonNegative(flow.angularDrag));

			return effect.type <= FieldEffect::Type::Fluid && Validation::IsFinite(effect.vector) && Validation::IsFinite(effect.strength) && validFlow;
		}
	}

	ForceFieldRef::ForceFieldRef()
		: handle(), physicsWorld(nullptr)
	{}

	ForceFieldRef::ForceFieldRef(ForceFieldHandle handle, PhysicsWorld* physicsWorld)
		: handle(handle), physicsWorld(physicsWorld)
	{}

	ForceFieldDescription& ForceFieldRef::GetField() const
	{
		return physicsWorld->forceFields.GetInternalField(handle);
	}

	void ForceFieldRef::WakeRegion() const
	{
		physicsWorld->MarkToWakeInRegion(GetField());
	}

	bool ForceFieldRef::IsValid() const
	{
		return physicsWorld != nullptr && physicsWorld->ForceFieldExists(handle);
	}

	ForceFieldHandle ForceFieldRef::GetHandle() const
	{
		return handle;
	}

	ForceFieldDescription ForceFieldRef::GetDescription() const
	{
		return IsValid() ? GetField() : ForceFieldDescription();
	}

	void ForceFieldRef::SetDescription(const ForceFieldDescription& desc) const
	{
		QT_ASSERT(IsValidRegion(desc.region) && IsValidEffect(desc.effect) && desc.falloff <= FieldFalloff::Linear, "Invalid force field description");

		if (!IsValid())
			return;

		WakeRegion();
		GetField() = desc;
		WakeRegion();
	}

	Math::Pose ForceFieldRef::GetPose() const
	{
		return IsValid() ? GetField().region.GetPose() : Math::Pose::Identity();
	}

	void ForceFieldRef::SetPose(const Math::Pose& pose) const
	{
		QT_ASSERT(Validation::IsValidPose(pose), "The force field's pose must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		WakeRegion();
		GetField().region.pose = pose;
		WakeRegion();
	}

	Math::Vector3 ForceFieldRef::GetPosition() const
	{
		return IsValid() ? GetField().region.GetPose().position : Math::Vector3::Zero();
	}

	void ForceFieldRef::SetPosition(const Math::Vector3& position) const
	{
		QT_ASSERT(Validation::IsFinite(position), "The force field's position must be finite");

		SetPose(Math::Pose(position, GetRotation()));
	}

	Math::Quaternion ForceFieldRef::GetRotation() const
	{
		return IsValid() ? GetField().region.GetPose().rotation : Math::Quaternion::Identity();
	}

	void ForceFieldRef::SetRotation(const Math::Quaternion& rotation) const
	{
		QT_ASSERT(Validation::IsFinite(rotation) && rotation.LengthSqr() > 0.0f, "The force field's rotation must be finite and non-zero");

		SetPose(Math::Pose(GetPosition(), rotation));
	}

	FieldRegion ForceFieldRef::GetRegion() const
	{
		return IsValid() ? GetField().region : FieldRegion();
	}

	void ForceFieldRef::SetRegion(const FieldRegion& region) const
	{
		QT_ASSERT(IsValidRegion(region), "Invalid force field region: a sphere needs a radius > 0, a box a size > 0");

		if (!IsValid())
			return;

		WakeRegion();
		GetField().region = region;
		WakeRegion();
	}

	FieldEffect ForceFieldRef::GetEffect() const
	{
		return IsValid() ? GetField().effect : FieldEffect();
	}

	void ForceFieldRef::SetEffect(const FieldEffect& effect) const
	{
		QT_ASSERT(IsValidEffect(effect), "The force field's effect must be finite");

		if (!IsValid())
			return;

		GetField().effect = effect;
		WakeRegion();
	}

	FieldFalloff ForceFieldRef::GetFalloff() const
	{
		return IsValid() ? GetField().falloff : FieldFalloff::None;
	}

	void ForceFieldRef::SetFalloff(FieldFalloff falloff) const
	{
		QT_ASSERT(falloff <= FieldFalloff::Linear, "Unknown force field falloff");

		if (!IsValid())
			return;

		GetField().falloff = falloff;
		WakeRegion();
	}

	LayerMask ForceFieldRef::GetLayerMask() const
	{
		return IsValid() ? GetField().layerMask : LayerMask::All();
	}

	void ForceFieldRef::SetLayerMask(LayerMask layerMask) const
	{
		if (!IsValid())
			return;

		// Both masks: bodies on layers it leaves wake too, so they stop feeling it.
		WakeRegion();
		GetField().layerMask = layerMask;
		WakeRegion();
	}
}
