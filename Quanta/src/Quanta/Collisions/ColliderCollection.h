#pragma once

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Collisions/Collider.h>
#include <Quanta/Collisions/ColliderDescription.h>
#include <Quanta/Handles/ColliderHandle.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Rigidbodies/RigidbodyMemoryLocation.h>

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
				colliders[index] = { desc.owner, desc.shape, desc.pose, broadPhase.AddStaticProxy(shapes.ComputeBounds(desc.shape, desc.pose), handle), desc.surfaceMaterial };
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
				colliders[index] = { desc.owner, desc.shape, massLocalPose, broadPhase.AddActiveProxy(shapes.ComputeBounds(desc.shape, world), handle), desc.surfaceMaterial };

				// Attach the collider to the rigidbody
				rigidbodies.AddAttachedCollider(desc.owner.GetOwnerHandle(), handle);

				break;
			}
			case OwnerType::Softbody:
				// Softbodies do not have a world pose for their colliders.
				worldPose[index] = {};
				colliders[index] = { desc.owner, desc.shape, {}, broadPhase.AddActiveProxy({}, handle), desc.surfaceMaterial }; // TODO: Actually calculate the bounds of a softbody, based on its particles. 
				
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
	
		void UpdateRigidbodyColliders(const RigidbodyCollection& rigidbodies, const ShapeCollection& shapes, BroadPhase& broadPhase, const float contactOffset, const float dt)
		{
			// Iterate over each active object's collider and update their bounds.

			const RigidbodySet& activeSet = rigidbodies.GetActiveSetReadOnly();

			for (int i = 0; i < activeSet.indexToHandle.size(); i++)
			{
				const std::vector<ColliderHandle>& bodyColliderHandles = activeSet.attachedColliders[i];
				const RigidbodyState& state = activeSet.currState[i];
				const RigidbodyVelocity& velocity = activeSet.vel[i];
				const CollisionDetectionMode collisionMode = activeSet.collisionDetectionMode[i];
				const Math::Vector3 displacement = dt * velocity.linearVel; // How far the body will move during the next step.
				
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
					
					// Add contact offset to bounds
					bounds.min -= contactOffset;
					bounds.max += contactOffset;

					// Expand bounds more based on current velocity
					if (collisionMode == CollisionDetectionMode::Speculative)
					{
						// Cover where the collider will be at the end of the step: grow only on the side it moves towards.
						bounds.min.x += std::min(displacement.x, 0.0f);
						bounds.min.y += std::min(displacement.y, 0.0f);
						bounds.min.z += std::min(displacement.z, 0.0f);

						bounds.max.x += std::max(displacement.x, 0.0f);
						bounds.max.y += std::max(displacement.y, 0.0f);
						bounds.max.z += std::max(displacement.z, 0.0f);
					}

					// Update proxy
					broadPhase.UpdateProxy(collider.broadPhaseProxy, bounds);
				}
			}
		}

		// Updates the positions of the colliders
		// of the broad phase pairs. Used to stabilize contact solve.
		void UpdateCandidateColliderPositions(const RigidbodyCollection& rigidbodies, const BroadPhase& broadPhase)
		{
			const std::vector<BroadPhasePair>& pairs = broadPhase.GetPairs();

			for (int i = 0; i < pairs.size(); i++)
			{
				ColliderHandle handle = pairs[i].colA;
				OwnerHandle owner = colliders[handle].owner;

				if (owner.GetOwnerType() == OwnerType::Rigidbody)
				{
					const RigidbodyMemoryLocation& memLoc = rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()];
					const RigidbodyState& state = rigidbodies.bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];

					const Collider& collider = colliders[handle];

					// Update world pose
					const Math::Pose& local = collider.localPose;   // Relative to the mass frame

					const Math::Pose world(
						state.position + state.rotation.Rotate(local.position),
						state.rotation * local.rotation);

					worldPose[handle] = world;
				}

				// Second collider
				handle = pairs[i].colB;
				owner = colliders[handle].owner;
				if (owner.GetOwnerType() == OwnerType::Rigidbody)
				{
					const RigidbodyMemoryLocation& memLoc = rigidbodies.handleToMemoryLocation[owner.GetOwnerHandle()];
					const RigidbodyState& state = rigidbodies.bodySets[memLoc.GetSetIndex()].currState[memLoc.GetIndex()];

					const Collider& collider = colliders[handle];

					// Update world pose
					const Math::Pose& local = collider.localPose;   // Relative to the mass frame

					const Math::Pose world(
						state.position + state.rotation.Rotate(local.position),
						state.rotation * local.rotation);

					worldPose[handle] = world;
				}
			}

		}

		void UpdateSoftbodyColliders()
		{

		}
	};

}
