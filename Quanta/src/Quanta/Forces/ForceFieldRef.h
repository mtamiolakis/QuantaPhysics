#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/ForceFieldHandle.h>
#include <Quanta/Forces/ForceFieldDescription.h>

namespace Quanta
{
	class PhysicsWorld;

	class QUANTA_API ForceFieldRef
	{
	private:
		ForceFieldHandle handle;
		PhysicsWorld* physicsWorld;

		ForceFieldDescription& GetField() const;
		void WakeRegion() const;

	public:
		ForceFieldRef();
		ForceFieldRef(ForceFieldHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const;
		ForceFieldHandle GetHandle() const;

		ForceFieldDescription GetDescription() const;
		void SetDescription(const ForceFieldDescription& desc) const;

		// The region's pose: its centre, and the frame of directional effects.
		Math::Pose GetPose() const;
		void SetPose(const Math::Pose& pose) const;

		Math::Vector3 GetPosition() const;
		void SetPosition(const Math::Vector3& position) const;

		FieldRegion GetRegion() const;
		void SetRegion(const FieldRegion& region) const;

		FieldEffect GetEffect() const;
		void SetEffect(const FieldEffect& effect) const;

		FieldFalloff GetFalloff() const;
		void SetFalloff(FieldFalloff falloff) const;

		LayerMask GetLayerMask() const;
		void SetLayerMask(LayerMask layerMask) const;
	};
}