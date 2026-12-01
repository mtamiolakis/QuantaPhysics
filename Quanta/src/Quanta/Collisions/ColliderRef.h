#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>

#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>

namespace Quanta
{
	class PhysicsWorld;
	struct FluidFlow;
	struct Explosion;

	class QUANTA_API ColliderRef
	{
	private:
		ColliderHandle handle;
		PhysicsWorld* physicsWorld;

		Math::Pose MassToBody(RigidbodyHandle body, const Math::Pose& massFrame) const;

		Math::Pose BodyToMass(RigidbodyHandle body, const Math::Pose& bodyFrame) const;

		void WakeAffectedBodies() const;

	public:
		ColliderRef(ColliderHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const;
		ColliderHandle GetHandle() const;
		OwnerHandle GetOwner() const;

		ShapeHandle GetShape() const;

		// Gets the local pose, relative to the owner body's origin.
		Math::Pose GetLocalPose() const;

		// Sets the local pose, relative to the owner body's origin.
		void SetLocalPose(const Math::Pose& pose) const;

		Math::Pose GetWorldPose() const;
		Math::Bounds GetBounds() const;						// the broad-phase bounds

		int GetLayer() const;
		void SetLayer(int layer) const;
		
		bool GetIsTrigger() const;
		void SetIsTrigger(bool trigger) const;
		
		SurfaceMaterialHandle GetSurfaceMaterial() const;
		void SetSurfaceMaterial(SurfaceMaterialHandle material) const;

		// Applies the fluid's drag and lift to this collider's body for the next step. Ignored for statics and triggers.
		void ApplyFluidForce(const FluidFlow& flow, bool wake = true) const;

		// Pushes this collider's body as if the explosion went off, waking it if needed.
		void ApplyExplosion(const Explosion& explosion) const;
	};

}