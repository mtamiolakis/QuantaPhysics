#pragma once

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Collisions/Collider.h>
#include <Quanta/Collisions/ColliderDescription.h>
#include <Quanta/Handles/ColliderHandle.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>
#include <Quanta/Rigidbodies/Rigidbody.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodySet.h>

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Collisions/BroadPhase/BroadPhase.h>

#include <vector>

namespace Quanta
{
	// A collection of all the colliders in the world.
	// Includes a broad phase 
	class ColliderCollection
	{
	private:
		Collections::IdPool idPool;

	public:

		ColliderCollection() = default;

		std::vector<Collider> colliders;

		std::vector<Math::Pose> worldPose;

		ColliderHandle Add(const ColliderDescription& desc, const ShapeCollection& shapes, RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, BroadPhase& broadPhase)
		{
			// Place the collider in the first free slot.

			const int index = idPool.Get();
			const ColliderHandle handle = ColliderHandle(index);

			// Ensure size
			if (index >= colliders.size())
			{
				colliders.resize(index + 1);
				worldPose.resize(index + 1);
			}

			// Find world Pose.
			switch (desc.owner.GetOwnerType())
			{
			case OwnerType::None:
			{
				worldPose[index] = desc.pose;
				colliders[index] = { desc.owner, desc.shape, desc.pose, broadPhase.AddStaticProxy(shapes.ComputeBounds(desc.shape, desc.pose), handle) };
			}
				break;
			case OwnerType::Rigidbody:
			{
				const RigidbodyMemoryLocation& memLoc = rigidbodies.handleToMemoryLocation[desc.owner.GetOwnerHandle()];
				const RigidbodySet& set = rigidbodies.bodySets[memLoc.GetSetIndex()];

				const RigidbodyState& state = set.currState[memLoc.GetIndex()];
				const Math::Pose& localMassPose = set.localMassPose[memLoc.GetIndex()];

				// The collider is given as a local pose relative to the rb origin.
				// We convert it to be relative to the mass frame before storing it:
				// massLocal = inverse(localMass) * local
				const Math::Quaternion invMassRotation = localMassPose.rotation.Inverse();

				const Math::Pose massLocalPose(
					invMassRotation.Rotate(desc.pose.position - localMassPose.position),
					invMassRotation * desc.pose.rotation);

				// World pose: the mass frame's world pose combined with the collider's pose in the mass frame.
				const Math::Pose world(
					state.position + state.rotation.Rotate(massLocalPose.position),
					state.rotation * massLocalPose.rotation);

				worldPose[index] = world;
				colliders[index] = { desc.owner, desc.shape, massLocalPose, broadPhase.AddActiveProxy(shapes.ComputeBounds(desc.shape, world), handle) };

				// Attach the collider to the rigidbody
				rigidbodies.AddAttachedCollider(desc.owner.GetOwnerHandle(), handle);

				break;
			}
			case OwnerType::Softbody:
				// Softbodies do not have a world pose for their colliders.
				worldPose[index] = {};
				colliders[index] = { desc.owner, desc.shape, {}, broadPhase.AddActiveProxy({}, handle) }; // TODO: Actually calculate the bounds of a softbody, based on its particles. 
				
				// TODO: Attach collider to softbody.
				break;

			default:
				assert(false);
			}

			return handle;
		}

		void Remove(const ColliderHandle handle, const ShapeCollection& shapes, RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, BroadPhase& broadPhase)
		{
			assert(idPool.IsIdUsed(handle));

			// Get the collider data
			Collider& col = colliders[handle];

			// Remove collider from attached colliders
			switch (col.owner.GetOwnerType())
			{
				case OwnerType::None:
					// We don't need to to anything
					break;
				case OwnerType::Rigidbody:
				{
					RigidbodyHandle rbHandle = col.owner.GetOwnerHandle();
					rigidbodies.RemoveAttachedCollider(rbHandle, handle);
					break;
				}
				case OwnerType::Softbody:
					// TODO: Remove from softbodies attached colliders
					break;
			}

			// Remove from broadphase
			broadPhase.RemoveProxy(col.broadPhaseProxy);

			// Just remove from pool
			idPool.Release(handle);
		}
	
		void UpdateRigidbodyColliders(const RigidbodyCollection& rigidbodies, const ShapeCollection& shapes, BroadPhase& broadPhase, const float dt)
		{
			// Iterate over each active object's collider and update their bounds.

			const RigidbodySet& activeSet = rigidbodies.GetActiveSetReadOnly();

			for (int i = 0; i < activeSet.indexToHandle.size(); i++)
			{
				const std::vector<ColliderHandle>& bodyColliderHandles = activeSet.attachedColliders[i];
				const RigidbodyState& state = activeSet.currState[i];
				const RigidbodyVelocity& velocity = activeSet.vel[i];
				
				// Iterate over colliders
				for (int j = 0; j < bodyColliderHandles.size(); j++)
				{
					const ColliderHandle handle = bodyColliderHandles[j];

					const Collider& collider = colliders[handle];

					// Update world pose
					const Math::Pose& local = collider.localPose;   // Relative to the mass frame

					const Math::Pose world(
						state.position + state.rotation.Rotate(local.position),
						state.rotation * local.rotation);

					worldPose[handle] = world;

					// Compute Bounds
					Math::Bounds bounds = shapes.ComputeBounds(collider.shape, world);
					
					// Expand bounds based on velocity.
					//const float reach = bounds.Extents().Length();
					//const float margin = contactOffset + (velocity.linearVel.Length() + velocity.angularVel.Length() * reach) * dt;
					//bounds.min = bounds.min - Vector3::FromNumber(margin);
					//bounds.max = bounds.max + Vector3::FromNumber(margin);
					//float margin = 0.02f;
					//bounds.min = bounds.min - Math::Vector3::FromNumber(margin);
					//bounds.max = bounds.max + Math::Vector3::FromNumber(margin);
					const float contactOffset = 0.01f;
					const float reach = bounds.Extents().Length();
					const float margin = contactOffset + (velocity.linearVel.Length() + velocity.angularVel.Length() * reach) * dt;
					bounds.min = bounds.min - Math::Vector3::FromNumber(margin);
					bounds.max = bounds.max + Math::Vector3::FromNumber(margin);

					// Update proxy
					broadPhase.UpdateProxy(collider.broadPhaseProxy, bounds);
				}
			}
		}

		void UpdateSoftbodyColliders()
		{

		}
	};

}
