#pragma once

#include <QUANTA_API.h>

#include <Quanta/Solver/XPBDSolver.h>
#include <Quanta/PhysicsWorldOptions.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyRef.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/Descriptions/DistanceJointDescription.h>
#include <Quanta/Joints/Descriptions/FixedJointDescription.h>
#include <Quanta/Joints/Descriptions/BallJointDescription.h>
#include <Quanta/Joints/Descriptions/HingeJointDescription.h>
#include <Quanta/Joints/Descriptions/SliderJointDescription.h>

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>

#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/RigidColliderDescription.h>
#include <Quanta/Collisions/ColliderRef.h>

#include <Quanta/SurfaceMaterials/SurfaceMaterialDescription.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialCollection.h>

#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/BroadPhase/BroadPhasePair.h>
#include <Quanta/Collisions/NarrowPhase/NarrowPhase.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/CollisionFilter.h>

#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/LayerMask.h>

#include <Quanta/Queries/RaycastResult.h>
#include <Quanta/Queries/RayTests.h>

#include <Quanta/Shapes/RayShapeHit.h>
#include <Quanta/Softbodies/RaySoftbodyHit.h>

#include <Quanta/Collisions/Overlap/Overlap.h>

#include <Quanta/Joints/Refs/JointRefBase.h>

#include <Quanta/Collections/ThreadPool.h>

#include <Quanta/Collisions/TriggerSystem.h>

#include <type_traits>

namespace Quanta
{
	// Holds all the physics data
	class QUANTA_API PhysicsWorld
	{
		friend class TriggerSystem; // For overlap checks

	private:
		PhysicsWorldMemoryAllocationOptions allocationOptions;

		bool RaycastCollider(const Math::Ray& r, const ColliderHandle colHandle, const Collider& col, RaycastResult& hit)
		{

			const Math::Pose worldPose = colliders.worldPose[colHandle];

			// Test against rigid shape
			if (col.owner.GetOwnerType() == OwnerType::Rigidbody || col.owner.GetOwnerType() == OwnerType::None)
			{
				RayShapeHit shapeHit;
				if (RaycastShape(r, col.shape, worldPose, shapes, shapeHit))
				{
					hit.collider = colHandle;
					hit.owner = col.owner;
					hit.distance = shapeHit.distance;
					hit.worldPosition = shapeHit.worldPosition;
					hit.worldNormal = shapeHit.worldNormal;

					return true;
				}

				// No hit
				return false;
			}

			// Test against softbody
			else
			{
				// Get the body.
				Softbody& body = softbodies.GetInternalSoftbody(col.owner.GetOwnerHandle());
				
				RaySoftbodyHit softHit;

				if (body.Raycast(r, softHit))
				{
					hit.collider = colHandle;
					hit.owner = col.owner;
					hit.distance = softHit.distance;
					hit.worldPosition = softHit.worldPosition;
					hit.worldNormal = softHit.worldNormal;

					// Hit particle
					if (softHit.particleIndex != -1)
					{
						hit.index = softHit.particleIndex;
						hit.barycentric = Math::Vector3::FromNumber(-1.0f);
					}

					// Hit triangle
					else
					{
						hit.index = softHit.triangleIndex;
						hit.barycentric = softHit.barycentric;
					}

					return true;
				}

				// No hit
				return false;
			}
		}

		template <typename T>
		bool OverlapCollider(const T& shape, const Math::Pose& shapePose, const ColliderHandle colHandle, const Collider& col)
		{
			const Math::Pose worldPose = colliders.worldPose[colHandle];

			// Test against rigid shape
			if (col.owner.GetOwnerType() == OwnerType::Rigidbody || col.owner.GetOwnerType() == OwnerType::None)
			{
				return Overlap(shape, shapePose, col.shape, worldPose, shapes);
			}

			// Test against softbody
			else
			{
				// Get the body.
				Softbody& body = softbodies.GetInternalSoftbody(col.owner.GetOwnerHandle());

				return body.Overlap(shape, shapePose);
			}
		}

		// Casts the ray against every collider it may hit, and calls onHit for each actual hit.
		// onHit returns the distance to keep searching up to: the same value to keep everything,
		// a shorter one to only accept nearer hits, or a negative one to stop.
		template <typename OnHit>
		void RaycastQuery(const Math::Ray& ray, const LayerMask& layerMask, bool hitTriggers, OnHit&& onHit)
		{
			float maxDistance = ray.distance;
			const Math::Vector3 invDir(1.0f / ray.direction.x, 1.0f / ray.direction.y, 1.0f / ray.direction.z);

			broadPhase.Query(
				[&](const Math::Bounds& b) { return RaycastBounds(b, ray.origin, invDir, maxDistance); },
				[&](ColliderHandle c)
				{
					// TODO: Store collider indformation within the broad phase so that we avoid dual search in arrays.
					const Collider& col = colliders.colliders[c];
					if (!layerMask.CheckLayer(col.GetLayer()))
						return true;

					// Ignore trigger colliders
					if (!hitTriggers && col.GetIsTrigger())
						return true;

					Math::Ray shortened = ray;
					shortened.distance = maxDistance;

					RaycastResult hit;
					if (!RaycastCollider(shortened, c, col, hit))   // shape, triangles or particles
						return true;

					maxDistance = onHit(hit);
					return maxDistance >= 0.0f;
				});
		}

	public:
		PhysicsWorldOptions options;

		// Body Collections
		SoftbodyCollection softbodies;
		RigidbodyCollection rigidbodies;

		// Joint Collection
		JointCollection joints;

		// Collisions
		ShapeCollection shapes;
		ColliderCollection colliders;
		BroadPhase broadPhase;
		NarrowPhase narrowPhase;
		SurfaceMaterialCollection surfaceMaterials;
		CollisionFilter collisionFilter;
		TriggerSystem triggers;

		// Integration & Solving
		XPBDSolver solver;

		// Multithreading
		Quanta::Collections::ThreadPool threadPool;

		PhysicsWorld();
		PhysicsWorld(const PhysicsWorldMemoryAllocationOptions& allocOptions, const PhysicsWorldOptions& options);

		// Step the simulation forward.
		void TimeStep(float dt);

		// ------ Softbodies -------
		SoftbodyHandle Add(const SoftbodyDescription& desc, const Math::Pose& spawnPose)
		{
			return softbodies.Add(desc, spawnPose);
		}

		void Remove(const SoftbodyHandle handle)
		{
			assert(softbodies.SoftbodyExists(handle));

			// Before removing the body, remove all attached joints, if any.
			std::vector<JointHandle> attachedJoints = softbodies.GetAttachedJoints(handle);

			for (int j = attachedJoints.size() - 1; j >= 0; j--)
			{
				if (joints.JointExists(attachedJoints[j])) // Double check that joint exist before removing.
					joints.Remove(attachedJoints[j], softbodies, rigidbodies, collisionFilter);
			}

			// Remove body collider if any.
			const SoftbodyMemoryLocation& memLoc = softbodies.handleToMemoryLocation[handle];
			const Softbody& sb = softbodies.bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];

			if (sb.hasCollision)
			{
				// Remove from trigger system first
				triggers.OnColliderRemoved(sb.collision.collider);

				colliders.Remove(sb.collision.collider, shapes, rigidbodies, softbodies, broadPhase, collisionFilter);
			}

			// Remove the body itself.
			softbodies.Remove(handle);
		}

		SoftbodyRef GetReference(const SoftbodyHandle handle)
		{
			return softbodies.GetSoftbodyReference(handle);
		}

		// ------ Rigidbodies -------
		RigidbodyHandle Add(const RigidbodyDescription& desc, const Math::Pose& spawnPose)
		{
			return rigidbodies.Add(desc, spawnPose);
		}

		void Remove(const RigidbodyHandle& handle)
		{
			assert(rigidbodies.RigidbodyExists(handle));

			// Before removing the body, remove all attached joints, if any.
			std::vector<JointHandle> attachedJoints = rigidbodies.GetAttachedJoints(handle);

			for (int j = attachedJoints.size() - 1; j >= 0; j--)
			{
				if (joints.JointExists(attachedJoints[j])) // Double check that joint exist before removing.
					joints.Remove(attachedJoints[j], softbodies, rigidbodies, collisionFilter);
			}

			// Remove body colliders if any.
			std::vector<ColliderHandle> attachedColliders = rigidbodies.GetAttachedColliders(handle);
			for (int c = attachedColliders.size() - 1; c >= 0; c--)
			{
				const ColliderHandle col = attachedColliders[c];

				// Remove from triggers
				triggers.OnColliderRemoved(col);

				colliders.Remove(col, shapes, rigidbodies, softbodies, broadPhase, collisionFilter);
			}

			// Remove the body itself.
			rigidbodies.Remove(handle);
		}

		RigidbodyRef GetReference(const RigidbodyHandle handle)
		{
			return RigidbodyRef(handle, this);
		}

		const std::vector<ColliderHandle>& GetAttachedColliders(const RigidbodyHandle handle) const
		{
			return rigidbodies.GetAttachedColliders(handle);
		}

		// ------ Joints -------
		JointHandle Add(const DistanceJointDescription& desc)
		{
			return joints.Add(desc, softbodies, rigidbodies, collisionFilter);
		}

		JointHandle Add(const FixedJointDescription& desc)
		{
			return joints.Add(desc, rigidbodies, collisionFilter);
		}

		JointHandle Add(const BallJointDescription& desc)
		{
			return joints.Add(desc, rigidbodies, collisionFilter);
		}

		JointHandle Add(const HingeJointDescription& desc)
		{
			return joints.Add(desc, rigidbodies, collisionFilter);
		}

		JointHandle Add(const SliderJointDescription& desc)
		{
			return joints.Add(desc, rigidbodies, collisionFilter);
		}

		template <typename TJointRef>
		TJointRef GetJointReference(const JointHandle handle)
		{
			static_assert(std::is_base_of_v<JointRefBase, TJointRef>, "TJointRef must be a joint reference type.");
			return TJointRef(handle, this);
		}

		void Remove(const JointHandle handle)
		{
			// Remove the actual joint and from to the internal lookup data of the bodies.
			joints.Remove(handle, softbodies, rigidbodies, collisionFilter);
		}

		// ------ Shapes -------
		template <typename T>
		ShapeHandle Add(const T& shape)
		{
			return shapes.Add<T>(shape);
		}

		void Remove(const ShapeHandle handle)
		{
			shapes.Remove(handle);
		}

		// ------ Surface Materials -------
		SurfaceMaterialHandle Add(const SurfaceMaterialDescription& desc)
		{
			return surfaceMaterials.Add(desc);
		}

		void Update(const SurfaceMaterialHandle handle, const SurfaceMaterialDescription& desc)
		{
			surfaceMaterials.Update(handle, desc);
		}

		void Remove(const SurfaceMaterialHandle handle)
		{
			surfaceMaterials.Remove(handle);
		}

		SurfaceMaterialDescription ExtractDescription(const SurfaceMaterialHandle handle)
		{
			return surfaceMaterials.ExtractDescripion(handle);
		}

		// ------ Colliders -------
		ColliderHandle Add(const RigidColliderDescription& desc)
		{
			auto handle = colliders.Add(desc, shapes, rigidbodies, broadPhase);

			// TODO: If this gets slow for complex colliders, we can utilize a mark diry flag and update all before a time step.
			if (desc.owner.GetOwnerType() == OwnerType::Rigidbody)
				rigidbodies.UpdateAutomaticMassProperties(desc.owner.GetOwnerHandle(), colliders, joints, shapes);

			// Add to triggers if the added collider is trigger.
			if (desc.isTrigger)
				triggers.AddTrigger(handle);

			return handle;
		}

		ColliderHandle Add(const SoftColliderDescription& desc)
		{
			auto handle = colliders.Add(desc, softbodies, broadPhase);

			// TODO: support soft colliders as triggers
			assert(!desc.GetIsTrigger());

			// Add to triggers if the added collider is trigger.
			if (desc.GetIsTrigger())
				triggers.AddTrigger(handle);

			return handle;
		}

		ColliderRef GetReference(ColliderHandle handle)
		{
			return ColliderRef(handle, this);
		}

		void IgnoreCollision(const ColliderHandle a, const ColliderHandle b, bool ignore = true)
		{
			collisionFilter.SetIgnored(a, b, ignore);
		}

		void Remove(const ColliderHandle handle)
		{
			const OwnerHandle owner = colliders.colliders[handle].owner;

			// Remove first from trigger system
			triggers.OnColliderRemoved(handle);

			colliders.Remove(handle, shapes, rigidbodies, softbodies, broadPhase, collisionFilter);

			// TODO: If this gets slow for complex colliders, we can utilize a mark diry flag and update all before a time step.
			if (owner.GetOwnerType() == OwnerType::Rigidbody)
				rigidbodies.UpdateAutomaticMassProperties(owner.GetOwnerHandle(), colliders, joints, shapes);
		}

		const TriggerEvents& GetTriggerEvents() const { return triggers.GetEvents(); }
		const std::vector<ColliderHandle>& GetTriggerOverlaps(ColliderHandle trigger) const { return triggers.GetOverlaps(trigger); }

		// ------ Queries ------
		// Closest hit.
		bool PhysicsWorld::Raycast(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult& hit)
		{
			QT_PROFILE_SCOPE("Raycast");

			bool found = false;
			RaycastQuery(ray, layerMask, hitTriggers, [&](const RaycastResult& h)
				{
					hit = h;
					found = true;
					return h.distance;            // only nearer hits from now on
				});
			return found;
		}

		// Any hit: stop at the first.
		bool PhysicsWorld::RaycastAny(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult& hit)
		{
			QT_PROFILE_SCOPE("Raycast Any");

			bool found = false;
			RaycastQuery(ray, layerMask, hitTriggers, [&](const RaycastResult& h)
				{
					hit = h;
					found = true;
					return -1.0f;
				});
			return found;
		}

		// Every hit, nearest first.
		int PhysicsWorld::RaycastAll(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, std::vector<RaycastResult>& hits)
		{
			QT_PROFILE_SCOPE("Raycast All");

			hits.clear();
			RaycastQuery(ray, layerMask, hitTriggers, [&](const RaycastResult& h)
				{
					hits.push_back(h);
					return ray.distance;       // keep the full length
				});

			// Sort nearest - far.
			std::sort(hits.begin(), hits.end(), [](const RaycastResult& a, const RaycastResult& b) { return a.distance < b.distance; });
			return (int)hits.size();
		}

		int OverlapSphere(const Sphere& sphere, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
		{
			QT_PROFILE_SCOPE("Overlap Sphere");

			// Compute Sphere bounds
			Math::Bounds sphereBounds = sphere.ComputeBounds(worldPose);

			int startSize = outResult.size();

			broadPhase.Query(
				[&](const Math::Bounds& b) { return sphereBounds.Overlaps(b); },
				[&](ColliderHandle c)
				{
					// TODO: Store collider indformation within the broad phase so that we avoid dual search in arrays.
					const Collider& col = colliders.colliders[c];
					if (!layerMask.CheckLayer(col.GetLayer()))
						return true;

					// Ignore trigger colliders
					if (!hitTriggers && col.GetIsTrigger())
						return true;

					// Check if actually overlap
					if (OverlapCollider(sphere, worldPose, c, col))
						outResult.push_back(c);

					return true; // Continue always to gather all colliders.
				});

			return static_cast<int>(outResult.size() - startSize);
		}

		int OverlapCapsule(const Capsule& capsule, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
		{
			QT_PROFILE_SCOPE("Overlap Capsule");

			// Compute Capsule bounds
			Math::Bounds capsuleBounds = capsule.ComputeBounds(worldPose);

			int startSize = outResult.size();

			broadPhase.Query(
				[&](const Math::Bounds& b) { return capsuleBounds.Overlaps(b); },
				[&](ColliderHandle c)
				{
					// TODO: Store collider indformation within the broad phase so that we avoid dual search in arrays.
					const Collider& col = colliders.colliders[c];
					if (!layerMask.CheckLayer(col.GetLayer()))
						return true;

					// Ignore trigger colliders
					if (!hitTriggers && col.GetIsTrigger())
						return true;

					// Check if actually overlap
					if (OverlapCollider(capsule, worldPose, c, col))
						outResult.push_back(c);

					return true; // Continue always to gather all colliders.
				});

			return static_cast<int>(outResult.size() - startSize);
		}

		int OverlapBox(const Box& box, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult)
		{
			QT_PROFILE_SCOPE("Overlap Box");

			// Compute Capsule bounds
			Math::Bounds boxBounds = box.ComputeBounds(worldPose);

			int startSize = outResult.size();

			broadPhase.Query(
				[&](const Math::Bounds& b) { return boxBounds.Overlaps(b); },
				[&](ColliderHandle c)
				{
					// TODO: Store collider indformation within the broad phase so that we avoid dual search in arrays.
					const Collider& col = colliders.colliders[c];
					if (!layerMask.CheckLayer(col.GetLayer()))
						return true;

					// Ignore trigger colliders
					if (!hitTriggers && col.GetIsTrigger())
						return true;

					// Check if actually overlap
					if (OverlapCollider(box, worldPose, c, col))
						outResult.push_back(c);

					return true; // Continue always to gather all colliders.
				});

			return static_cast<int>(outResult.size() - startSize);
		}

		// Clears the simulation of all bodies.
		void Clear()
		{
			// Bodies
			softbodies.Clear();
			rigidbodies.Clear();

			// Collisions
			shapes.Clear();
			colliders.Clear();
			triggers.Clear();
			collisionFilter.Clear();
			surfaceMaterials.Clear();
			broadPhase.Clear();

			// Joints
			joints.Clear();
		}
	};
}
