#include "qtpch.h"
#include "ColliderRef.h"

#include <Quanta/Diagnostics/Validation.h>

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Forces/FluidForce.h>
#include <Quanta/Forces/ExplosionImpulse.h>

namespace Quanta
{
	ColliderRef::ColliderRef(ColliderHandle handle, PhysicsWorld* physicsWorld)
		: handle(handle), physicsWorld(physicsWorld)
	{}

	Math::Pose ColliderRef::MassToBody(RigidbodyHandle body, const Math::Pose& massFrame) const
	{
		return body.IsValid() ? physicsWorld->rigidbodies.GetInternalLocalMassPose(body).LocalToWorld(massFrame) : massFrame;
	}
	
	Math::Pose ColliderRef::BodyToMass(RigidbodyHandle body, const Math::Pose& bodyFrame) const
	{
		return body.IsValid() ? physicsWorld->rigidbodies.GetInternalLocalMassPose(body).WorldToLocal(bodyFrame) : bodyFrame;
	}

	void ColliderRef::WakeAffectedBodies() const
	{
		Collider& col = physicsWorld->colliders.GetInternalCollider(handle);
		
		switch (col.owner.GetOwnerType())
		{
		case OwnerType::Rigidbody:
			physicsWorld->MarkToWake(RigidbodyHandle(col.owner.GetOwnerHandle()));
			return;
		case OwnerType::Softbody:
			physicsWorld->MarkToWake(SoftbodyHandle(col.owner.GetOwnerHandle()));
			return;
		case OwnerType::None:
			physicsWorld->MarkToWakeAroundCollider(handle);
			return;
		}
	}

	bool ColliderRef::IsValid() const
	{
		return physicsWorld != nullptr && physicsWorld->colliders.ColliderExists(handle);
	}

	ColliderHandle ColliderRef::GetHandle() const
	{
		return handle;
	}

	ShapeHandle ColliderRef::GetShape() const
	{
		if (!IsValid())
			return ShapeHandle();

		return physicsWorld->colliders.GetInternalCollider(handle).shape;
	}

	void ColliderRef::SetShape(ShapeHandle shape) const
	{
		QT_ASSERT(!IsValid() || physicsWorld->shapes.ShapeExists(shape), "The shape doesn't exist");

		if (!IsValid() || !physicsWorld->shapes.ShapeExists(shape))
			return;

		Collider& col = physicsWorld->colliders.GetInternalCollider(handle);
		if (col.shape == shape)
			return;

		const bool softOwner = col.owner.GetOwnerType() == OwnerType::Softbody;
		const bool softShape = ShapeCollection::IsDynamic(shape.GetShapeType());
		QT_ASSERT(!softOwner || softShape, "A softbody collider needs a softbody shape");
		QT_ASSERT(softOwner || !softShape, "A softbody shape needs its softbody as the collider owner");
		QT_ASSERT(!col.GetIsTrigger() || TriggerSystem::SupportsShape(shape.GetShapeType()),
			"Triggers support only primitive shapes (Sphere, Capsule, Box).");

		if (softOwner != softShape)
			return;

		if (softOwner)
		{
			const SoftbodyHandle body = col.owner.GetOwnerHandle();
			SoftbodyHandle shapeBody;
			physicsWorld->shapes.VisitDynamic(shape, [&](auto& s) { shapeBody = s.core.body; });

			const bool unused = physicsWorld->shapes.GetUserCount(shape) == 0;
			QT_ASSERT(shapeBody == body, "The shape was made for another softbody");
			QT_ASSERT(unused, "A softbody shape belongs to one collider");

			if (!(shapeBody == body) || !unused)
				return;

			// The old shape frees its per-body data, the new one picks its particles.
			physicsWorld->shapes.VisitDynamic(col.shape, [](auto& s) { s.OnDetach(); });

			const Softbody& sb = physicsWorld->softbodies.GetInternalSoftbody(body);
			const SoftbodyView view = sb.GetView();
			physicsWorld->shapes.VisitDynamic(shape, [&](auto& s) { s.OnAttach(view, handle, sb.topologyVersion); });
		}
		else
		{
			physicsWorld->WarnIfStaticShapeOnDynamicBody(col.owner, shape, col.GetIsTrigger());
		}

		// Move the use count: the old shape may drop to one user (owner found again on its next edit).
		physicsWorld->shapes.RemoveUser(col.shape, handle);
		col.shape = shape;
		physicsWorld->shapes.AddUser(shape, handle);

		physicsWorld->OnColliderShapeChanged(handle);
	}

	OwnerType ColliderRef::GetColliderOwnerType() const
	{
		if (!IsValid())
			return OwnerType::None;

		return physicsWorld->colliders.GetInternalCollider(handle).owner.GetOwnerType();
	}

	RigidbodyHandle ColliderRef::GetRigidbody() const
	{
		if (!IsValid())
			return RigidbodyHandle();

		const OwnerHandle owner = physicsWorld->colliders.GetInternalCollider(handle).owner;
		return owner.GetOwnerType() == OwnerType::Rigidbody ? RigidbodyHandle(owner.GetOwnerHandle()) : RigidbodyHandle();
	}

	SoftbodyHandle ColliderRef::GetSoftbody() const
	{
		if (!IsValid())
			return SoftbodyHandle();

		const OwnerHandle owner = physicsWorld->colliders.GetInternalCollider(handle).owner;
		return owner.GetOwnerType() == OwnerType::Softbody ? SoftbodyHandle(owner.GetOwnerHandle()) : SoftbodyHandle();
	}

	Math::Pose ColliderRef::GetLocalPose() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		auto& col = physicsWorld->colliders.GetInternalCollider(handle);

		// Only rigidbodies have local pose.
		if (col.owner.GetOwnerType() == OwnerType::Rigidbody)
		{
			return MassToBody(col.owner.GetOwnerHandle(), col.localPose);
		}

		return col.localPose; // Should be either world pose for statics or 0 for softbodies.
	}

	void ColliderRef::SetLocalPose(const Math::Pose& pose) const
	{
		QT_ASSERT(Validation::IsValidPose(pose), "The collider pose must be finite, with a non-zero rotation");

		if (!IsValid())
			return;

		Collider& col = physicsWorld->colliders.GetInternalCollider(handle);
		const Math::Pose normalized(pose.position, pose.rotation.Normalized());

		switch (col.owner.GetOwnerType())
		{
		case OwnerType::Rigidbody:
		{
			const RigidbodyHandle body = col.owner.GetOwnerHandle();

			// Stored relative to the body's mass frame.
			col.localPose = BodyToMass(body, normalized);

			// The collider moved, recalculate automatic centre of mass and inertia if needed.
			// Mass first: collider poses are kept in the mass frame.
			const Math::Pose massPose = physicsWorld->rigidbodies.GetInternalLocalMassPose(body);
			physicsWorld->rigidbodies.UpdateAutomaticMassProperties(body, physicsWorld->colliders, physicsWorld->joints, physicsWorld->shapes);

			// Apply new bounds
			const PhysicsWorldOptions& options = physicsWorld->GetWorldOptions();
			physicsWorld->colliders.UpdateRigidbodyColliders(body, physicsWorld->rigidbodies, physicsWorld->shapes, physicsWorld->broadPhase, options.broadPhaseMargin, options.speculativeDistance);
			physicsWorld->rigidbodies.MarkCollidersDirty(body);

			// A moved mass frame leaves the contact anchors behind: drop them. Otherwise the collider's pairs just detect again.
			const Math::Pose& newMassPose = physicsWorld->rigidbodies.GetInternalLocalMassPose(body);
			if (!(newMassPose.position == massPose.position) || !(newMassPose.rotation == massPose.rotation))
				physicsWorld->RemoveContactsOf(body);
			else
				physicsWorld->contactCache.ForceClearDetectionPoses(handle);

			if (!col.GetIsTrigger())
				WakeAffectedBodies();

			break;
		}
		case OwnerType::None:
		{
			// Wake up any bodies in the current position
			if (!col.GetIsTrigger())
				WakeAffectedBodies();

			// Static: the pose is its world pose.
			col.localPose = normalized;
			physicsWorld->colliders.GetInternalColliderWorldPose(handle) = normalized;
			physicsWorld->broadPhase.UpdateProxy(col.broadPhaseProxy, physicsWorld->shapes.ComputeBounds(col.shape, normalized), 0.0f);

			physicsWorld->contactCache.ForceClearDetectionPoses(handle);

			// Wake up any bodies in the updated position
			if (!col.GetIsTrigger())
				WakeAffectedBodies();

			break;
		}
		default:
			break;   // A softbody's collider is its particles, so nothing to set.
		}
	}

	Math::Pose ColliderRef::GetWorldPose() const
	{
		if (!IsValid())
			return Math::Pose::Identity();

		return physicsWorld->colliders.GetInternalColliderWorldPose(handle);
	}

	Math::Bounds ColliderRef::GetBounds() const
	{
		if (!IsValid())
			return Math::Bounds();

		return physicsWorld->broadPhase.GetBounds(physicsWorld->colliders.GetInternalCollider(handle).broadPhaseProxy);
	}

	int ColliderRef::GetLayer() const
	{
		if (!IsValid())
			return 0;

		return physicsWorld->colliders.GetInternalCollider(handle).GetLayer();
	}

	void ColliderRef::SetLayer(int layer) const
	{
		QT_ASSERT(layer >= 0 && layer < 32, "The layer must be in [0, 31]");

		if (!IsValid())
			return;

		// Invalid layer index
		if (layer < 0 || layer > 31)
			return;

		physicsWorld->colliders.GetInternalCollider(handle).SetLayer(layer);

		// Update proxy ref too.
		physicsWorld->broadPhase.UpdateColliderInfo(physicsWorld->colliders.colliders[handle].broadPhaseProxy, physicsWorld->colliders.colliders[handle].owner, layer, GetIsTrigger());

		// Wake up all affected bodies
		Collider& col = physicsWorld->colliders.GetInternalCollider(handle);
		if(!col.GetIsTrigger())
			WakeAffectedBodies();
	}

	bool ColliderRef::GetIsTrigger() const
	{
		if (!IsValid())
			return false;

		return physicsWorld->colliders.GetInternalCollider(handle).GetIsTrigger();
	}

	void ColliderRef::SetIsTrigger(bool trigger) const
	{
		if (!IsValid())
			return;

		QT_ASSERT(!trigger || TriggerSystem::SupportsShape(physicsWorld->colliders.colliders[handle].shape.GetShapeType()),
			"Triggers support only primitive shapes (Sphere, Capsule, Box).");

		physicsWorld->colliders.GetInternalCollider(handle).SetIsTrigger(trigger);

		// The collider updated, update mass properties.
		Collider& col = physicsWorld->colliders.GetInternalCollider(handle);
		if(col.owner.GetOwnerType() == OwnerType::Rigidbody)
			physicsWorld->rigidbodies.UpdateAutomaticMassProperties(RigidbodyHandle(col.owner.GetOwnerHandle()), physicsWorld->colliders, physicsWorld->joints, physicsWorld->shapes);

		// Update proxy ref.
		physicsWorld->broadPhase.UpdateColliderInfo(physicsWorld->colliders.colliders[handle].broadPhaseProxy, physicsWorld->colliders.colliders[handle].owner, GetLayer(), trigger);

		// Update trigger system
		trigger ? physicsWorld->triggers.AddTrigger(handle) : physicsWorld->triggers.RemoveTrigger(handle);


		WakeAffectedBodies();
	}

	bool ColliderRef::GetEnableContactEvents() const
	{
		if (!IsValid())
			return false;

		return physicsWorld->colliders.GetInternalCollider(handle).GetEnableContactEvents();
	}

	void ColliderRef::SetEnableContactEvents(bool enable) const
	{
		if (!IsValid())
			return;

		physicsWorld->colliders.GetInternalCollider(handle).SetEnableContactEvents(enable);
	}

	SurfaceMaterialHandle ColliderRef::GetSurfaceMaterial() const
	{
		if (!IsValid())
			return SurfaceMaterialHandle(0);

		return physicsWorld->colliders.GetInternalCollider(handle).surfaceMaterial;
	}

	void ColliderRef::SetSurfaceMaterial(SurfaceMaterialHandle material) const
	{
		QT_ASSERT(!IsValid() || physicsWorld->surfaceMaterials.MaterialExists(material), "The surface material doesn't exist");

		if (!IsValid())
			return;

		// Check material exists
		if (!physicsWorld->surfaceMaterials.MaterialExists(material))
			return;

		physicsWorld->colliders.GetInternalCollider(handle).surfaceMaterial = material;

		// Cached contacts carry the old material: make every pair detect again.
		physicsWorld->contactCache.ForceClearDetectionPoses();

		WakeAffectedBodies();
	}

	void ColliderRef::ApplyFluidForce(const FluidFlow& flow, bool wake) const
	{
		if (!IsValid())
			return;
		
		Quanta::ApplyFluidForce(*physicsWorld, handle, flow, wake);
	}

	void ColliderRef::ApplyExplosion(const Explosion& explosion) const
	{
		if (!IsValid())
			return;

		Quanta::ApplyExplosion(*physicsWorld, handle, explosion);
	}
}