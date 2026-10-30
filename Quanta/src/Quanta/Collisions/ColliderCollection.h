#pragma once

#include <Quanta/Collections/IdPool.h>
#include <Quanta/Collisions/Collider.h>
#include <Quanta/Collisions/RigidColliderDescription.h>
#include <Quanta/Handles/ColliderHandle.h>

#include <Quanta/Collisions/SoftColliders/SoftColliderDescription.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Rigidbodies/RigidbodyMemoryLocation.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodySet.h>

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/CollisionFilter.h>

#include <Quanta/Profiler/Profiler.h>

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

		ColliderHandle Add(const RigidColliderDescription& desc, const ShapeCollection& shapes, RigidbodyCollection& rigidbodies, BroadPhase& broadPhase)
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
				colliders[index].SetLayer(desc.layer);
				colliders[index].SetIsTrigger(desc.isTrigger);
			}
				break;
			case OwnerType::Rigidbody:
			{
				const RigidbodyState& state = rigidbodies.GetInternalBodyState(desc.owner.GetOwnerHandle());
				const Math::Pose& localMassPose = rigidbodies.GetInternalLocalMassPose(desc.owner.GetOwnerHandle());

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
				colliders[index].SetLayer(desc.layer);
				colliders[index].SetIsTrigger(desc.isTrigger);

				// Attach the collider to the rigidbody
				rigidbodies.AddAttachedCollider(desc.owner.GetOwnerHandle(), handle);

				break;
			}
			default:
				assert(false);
			}

			return handle;
		}

		ColliderHandle Add(const SoftColliderDescription& desc, SoftbodyCollection& softbodies, BroadPhase& broadPhase)
		{
			const int index = idPool.Get();
			const ColliderHandle handle = ColliderHandle(index);

			// Ensure size
			if (index >= colliders.size())
			{
				colliders.resize(index + 1);
				worldPose.resize(index + 1);
			}

			const SoftbodyMemoryLocation& memLoc = softbodies.handleToMemoryLocation[desc.body];
			Softbody& sb = softbodies.bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];

			assert(!sb.hasCollision); // Only one collider per softbody.

			sb.hasCollision = true;
			sb.collision.collisionType = desc.type;
			sb.collision.collider = handle;
			sb.collision.thickness = desc.thickness;
			sb.collision.selfCollision = desc.selfCollision;

			// Generate additional collision data used per collision type
			if (sb.collision.collisionType == SoftbodyCollisionType::SurfaceParticles)
			{
				std::vector<uint32_t> surfaceTriangles = {};
				sb.ComputeSurfaceTriangles(surfaceTriangles);

				sb.ComputeSurfaceParticles(surfaceTriangles, sb.collision.surfaceParticles);

				sb.collision.averageSurfaceEdge = sb.ComputeAverageEdgeLength(surfaceTriangles);
			}
			else if (sb.collision.collisionType == SoftbodyCollisionType::SurfaceTriangles)
			{
				sb.ComputeSurfaceTriangles(sb.collision.surfaceTriangles);

				// We need the particles too, for collision detection.
				sb.ComputeSurfaceParticles(sb.collision.surfaceTriangles, sb.collision.surfaceParticles);
			
				sb.collision.averageSurfaceEdge = sb.ComputeAverageEdgeLength(sb.collision.surfaceTriangles);
			}

			// Compute bounds
			Math::Bounds bounds = sb.ComputeCollisionBounds(0.0f);

			// Softbodies do not have a world pose for their colliders.
			worldPose[index] = {};
			colliders[index] = { OwnerHandle(desc.body), ShapeHandle(), Math::Pose::Identity(), broadPhase.AddActiveProxy(bounds, handle), desc.surfaceMaterial, 0u};

			colliders[index].SetLayer(desc.layer);
			colliders[index].SetIsTrigger(desc.isTrigger);

			return handle;
		}

		void Remove(const ColliderHandle handle, const ShapeCollection& shapes, RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, BroadPhase& broadPhase, CollisionFilter& collisionFilter)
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
					rigidbodies.RemoveAttachedCollider(col.owner.GetOwnerHandle(), handle);
					break;
				case OwnerType::Softbody:
					
					// Remove the collider from the softbody and clear any memory used
					const SoftbodyMemoryLocation& memLoc = softbodies.handleToMemoryLocation[col.owner.GetOwnerHandle()];
					Softbody& sb = softbodies.bodySets[memLoc.GetSetIndex()].bodies[memLoc.GetIndex()];

					sb.hasCollision = false;

					// Clear any memory if allocated
					sb.collision.surfaceParticles.clear();
					sb.collision.surfaceParticles.shrink_to_fit();

					sb.collision.surfaceTriangles.clear();
					sb.collision.surfaceTriangles.shrink_to_fit();

					break;
			}

			// Remove from broadphase
			broadPhase.RemoveProxy(col.broadPhaseProxy);

			// Remove from collisionFilter
			collisionFilter.RemoveCollider(handle);

			// Just remove from pool
			idPool.Release(handle);
		}
	
		bool ColliderExists(const ColliderHandle handle) const
		{
			return idPool.IsIdUsed(handle);
		}

		// Updates the rigidbody collider positions and their bounds in the broad phase and their world pose.
		void UpdateAllRigidbodyColliders(const RigidbodyCollection& rigidbodies, const ShapeCollection& shapes, BroadPhase& broadPhase, const float contactOffset, const float dt)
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

		void UpdateRigidbodyColliders(const RigidbodyHandle body, const RigidbodyCollection& rigidbodies, const ShapeCollection& shapes, BroadPhase& broadPhase, const float contactOffset)
		{
			const RigidbodyState& state = rigidbodies.GetInternalBodyState(body);
			const std::vector<ColliderHandle>& bodyColliderHandles = rigidbodies.GetAttachedColliders(body);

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

				// Update proxy
				broadPhase.UpdateProxy(collider.broadPhaseProxy, bounds);
			}
		}

		// Updates the positions of the colliders
		// of the broad phase pairs. Used to stabilize contact solve.
		void UpdateCandidateRigidbodyColliderPositions(const RigidbodyCollection& rigidbodies, const BroadPhase& broadPhase)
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

		// Updates the bounds of the softbodies in the broad phase
		void UpdateSoftbodyColliders(const SoftbodyCollection& softbodies, const ShapeCollection& shapes, BroadPhase& broadPhase, const float contactOffset, const float dt)
		{
			// Iterate over each active object's collider and update their bounds.

			const SoftbodySet& activeSet = softbodies.GetActiveSetReadOnly();

			for (int i = 0; i < activeSet.indexToHandle.size(); i++)
			{
				// Check if it has collider, and what type.
				const Softbody& body = activeSet.bodies[i];

				if (!body.hasCollision) // No collider for the body
					continue;

				const Collider& collider = colliders[body.collision.collider];

				// TODO: Maybe add collision detection modes?

				Math::Bounds bounds = body.ComputeCollisionBounds(dt);

				bounds.min -= contactOffset;
				bounds.max += contactOffset;

				broadPhase.UpdateProxy(collider.broadPhaseProxy, bounds);
			}
		}
	
		void Clear()
		{
			colliders.clear();
			worldPose.clear();
		}

		// Internal getters

		Collider& GetInternalCollider(const ColliderHandle handle)
		{
			return colliders[handle];
		}

		const Collider& GetInternalCollider(const ColliderHandle handle) const
		{
			return colliders[handle];
		}

		Math::Pose& GetInternalColliderWorldPose(const ColliderHandle handle)
		{
			return worldPose[handle];
		}

		const Math::Pose& GetInternalColliderWorldPose(const ColliderHandle handle) const
		{
			return worldPose[handle];
		}

	};

}
