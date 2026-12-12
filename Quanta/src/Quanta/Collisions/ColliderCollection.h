#pragma once

#include <Quanta/Diagnostics/Assert.h>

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
#include <Quanta/Softbodies/SoftbodyView.h>

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/CollisionFilter.h>

#include <Quanta/Profiler/Profiler.h>

#include <Quanta/Utilities/ParallelFor.h>

#include <algorithm>
#include <vector>

namespace Quanta
{
	// A collection of all the colliders in the world.
	// Includes a broad phase 
	class ColliderCollection
	{
	private:
		struct ProxyMove
		{
			BroadPhaseProxyIndex proxy;
			Simd::Bounds4 bounds;
		};

		// How a body moves during the next step, for growing its colliders' bounds.
		struct BodySweep
		{
			Math::Vector3 displacement;
			float turn;
			bool speculative;
		};

		static BodySweep ComputeSweep(const RigidbodyVelocity& velocity, const CollisionDetectionMode mode, const float dt)
		{
			const float turnSqr = dt * dt * velocity.angularVel.LengthSqr();
			return { dt * velocity.linearVel, turnSqr > 1e-8f ? std::min(std::sqrt(turnSqr), 2.0f) : 0.0f, mode == CollisionDetectionMode::Speculative };
		}

		static Math::Pose ColliderWorldPose(const RigidbodyState& state, const Collider& collider)
		{
			const Math::Pose& local = collider.localPose;
			return Math::Pose(state.position + state.rotation.Rotate(local.position), state.rotation * local.rotation);
		}

		// A rigid collider's broad phase bounds for the next step, at its world pose, swept by the body's motion when speculative.
		static Math::Bounds SweptBounds(const ShapeCollection& shapes, const Collider& collider, const Math::Pose& world, const BodySweep& sweep, const float speculativeDistance)
		{
			Math::Bounds bounds = shapes.ComputeBounds(collider.shape, world);

			if (sweep.speculative && sweep.turn > 0.0f)
			{
				// The shape turning about its origin, and its origin turning about the center of mass.
				shapes.ExpandBoundsForAngularVelocity(collider.shape, bounds, sweep.turn);
				ExpandBounds(bounds, sweep.turn * collider.localPose.position.Length());
			}

			bounds.min -= speculativeDistance;
			bounds.max += speculativeDistance;

			if (sweep.speculative)
			{
				// Cover where the collider will be at the end of the step: grow only on the side it moves towards.
				bounds.min.x += std::min(sweep.displacement.x, 0.0f);
				bounds.min.y += std::min(sweep.displacement.y, 0.0f);
				bounds.min.z += std::min(sweep.displacement.z, 0.0f);

				bounds.max.x += std::max(sweep.displacement.x, 0.0f);
				bounds.max.y += std::max(sweep.displacement.y, 0.0f);
				bounds.max.z += std::max(sweep.displacement.z, 0.0f);
			}

			return bounds;
		}

		Collections::IdPool idPool;

		// Temporary thread data.
		std::vector<std::vector<ProxyMove>> movesPerBlock; // Stores from each thread, which proxies need moving (updating of their enlarged bounds).

	public:

		ColliderCollection() = default;

		std::vector<Collider> colliders;

		std::vector<Math::Pose> worldPose;

		ColliderHandle Add(const ColliderDescription& desc, ShapeCollection& shapes, RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, BroadPhase& broadPhase)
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
				colliders[index] = { desc.owner, desc.shape, desc.pose, broadPhase.AddStaticProxy(shapes.ComputeBounds(desc.shape, desc.pose), handle, desc.owner, desc.layer, desc.isTrigger), desc.surfaceMaterial};
				colliders[index].SetLayer(desc.layer);
				colliders[index].SetTrigger(desc.isTrigger);
				colliders[index].SetContactEventsEnabled(desc.enableContactEvents);
			}
				break;
			case OwnerType::Rigidbody:
			{
				const RigidbodyState& state = rigidbodies.GetInternalState(desc.owner.GetOwnerHandle());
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

				Math::Bounds bounds = shapes.ComputeBounds(desc.shape, world);


				worldPose[index] = world;
				colliders[index] = { desc.owner, desc.shape, massLocalPose, broadPhase.AddActiveProxy(bounds, handle, desc.owner, desc.layer, desc.isTrigger), desc.surfaceMaterial };
				colliders[index].SetLayer(desc.layer);
				colliders[index].SetTrigger(desc.isTrigger);
				colliders[index].SetContactEventsEnabled(desc.enableContactEvents);

				// Attach the collider to the rigidbody
				rigidbodies.AddAttachedCollider(desc.owner.GetOwnerHandle(), handle);

				break;
			}
			case OwnerType::Softbody:
			{
				QT_ASSERT(ShapeCollection::IsDynamic(desc.shape.GetShapeType()), "Softbody colliders need a dynamic shape");

				const SoftbodyHandle body = desc.owner.GetOwnerHandle();
				const Softbody& sb = softbodies.GetInternalSoftbody(body);
				const SoftbodyView view = sb.GetView();

				// The shape picks its particles, and measures where they are.
				Math::Bounds bounds = Math::Bounds::Zero();
				shapes.VisitDynamic(desc.shape, [&](auto& shape)
					{
						QT_ASSERT(shape.core.body == body, "The shape was made for another softbody");
						shape.OnAttach(view, handle, sb.topologyVersion);
						bounds = shape.GetBounds();
					});

				// Dynamic shapes are in world space: no pose.
				worldPose[index] = Math::Pose::Identity();
				colliders[index] = { desc.owner, desc.shape, Math::Pose::Identity(), broadPhase.AddActiveProxy(bounds, handle, desc.owner, desc.layer, desc.isTrigger), desc.surfaceMaterial };
				colliders[index].SetLayer(desc.layer);
				colliders[index].SetTrigger(desc.isTrigger);
				colliders[index].SetContactEventsEnabled(desc.enableContactEvents);

				softbodies.AddAttachedCollider(body, handle);
				break;
			}

			default:
				QT_ASSERT(false, "Unknown collider owner type");
			}

			shapes.AddUser(desc.shape, handle);

			return handle;
		}

		void Remove(const ColliderHandle handle, ShapeCollection& shapes, RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, BroadPhase& broadPhase, CollisionFilter& collisionFilter)
		{
			QT_ASSERT(ColliderExists(handle), "Removing a collider that doesn't exist");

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
					softbodies.RemoveAttachedCollider(col.owner.GetOwnerHandle(), handle);
					shapes.VisitDynamic(col.shape, [](auto& shape) { shape.OnDetach(); });
					break;
			}

			// Remove from broadphase. The last proxy of the tree takes this one's index.
			const BroadPhaseMovedProxy moved = broadPhase.RemoveProxy(col.broadPhaseProxy);
			if (moved.moved)
				colliders[moved.collider].broadPhaseProxy = moved.proxy;

			// Remove from collisionFilter
			collisionFilter.RemoveCollider(handle);

			shapes.RemoveUser(col.shape, handle);

			// The freed slot refers to no shape (the in-use checks skip it).
			col.shape = ShapeHandle();

			// Just remove from pool
			idPool.Release(handle);
		}
	
		bool ColliderExists(const ColliderHandle handle) const
		{
			return handle >= 0 && handle < (int)colliders.size() && colliders[handle].shape.IsValid();
		}

		// Updates the bounds/position of all rigid colliders belonging to active rigidbodies.
		void UpdateActiveRigidbodyColliders(const RigidbodyCollection& rigidbodies, const ShapeCollection& shapes, BroadPhase& broadPhase, const float broadPhaseMargin, const float speculativeDistance, const float dt, Collections::ThreadPool& threadPool)
		{
			const RigidbodySet& activeSet = rigidbodies.GetActiveSet();

			movesPerBlock.resize(Utilities::kBlocksPerWorker * threadPool.GetWorkerCount());
			for (std::vector<ProxyMove>& moves : movesPerBlock)
				moves.clear();

			// Poses and bounds in parallel: each collider writes only its own pose, and the tree is only read.
			Utilities::ParallelFor(threadPool, (int)activeSet.indexToHandle.size(), 64, [&](int start, int end, int, int block)
				{
					std::vector<ProxyMove>& moves = movesPerBlock[block];

					for (int i = start; i < end; i++)
					{
						const RigidbodyState& state = activeSet.currState[i];
						const BodySweep sweep = ComputeSweep(activeSet.vel[i], activeSet.collisionDetectionMode[i], dt);

						for (const ColliderHandle handle : activeSet.attachedColliders[i])
						{
							const Collider& collider = colliders[handle];
							const Math::Pose world = ColliderWorldPose(state, collider);
							worldPose[handle] = world;

							Simd::Bounds4 enlarged;
							if (broadPhase.NeedsMove(collider.broadPhaseProxy, SweptBounds(shapes, collider, world, sweep, speculativeDistance), broadPhaseMargin, enlarged))
								moves.push_back({ collider.broadPhaseProxy, enlarged });
						}
					}
				});

			// TODO: Move leaves in parallel (per-subtree locks or a deferred refit) if we detect this loop in the profiler.
			for (const std::vector<ProxyMove>& moves : movesPerBlock)
			{
				for (const ProxyMove& move : moves)
					broadPhase.MoveProxy(move.proxy, move.bounds);
			}
		}

		// Updates the bounds of all softbody colliders belonging to active softbodies.
		void UpdateActiveSoftbodyColliders(const SoftbodyCollection& softbodies, ShapeCollection& shapes, BroadPhase& broadPhase, const float broadPhaseMargin, const float speculativeDistance, const float dt, Collections::ThreadPool& threadPool)
		{
			const SoftbodySet& activeSet = softbodies.GetActiveSet();

			// Update shape data.
			Utilities::ParallelFor(threadPool, (int)activeSet.bodies.size(), 1, [&](int start, int end, int worker, int)
				{
					for (int i = start; i < end; i++)
					{
						const Softbody& body = activeSet.bodies[i];
						if (body.attachedColliders.empty())
							continue;

						const SoftbodyView view = body.GetView();

						for (const ColliderHandle handle : body.attachedColliders)
						{
							shapes.VisitDynamic(colliders[handle].shape, [&](auto& shape)
								{
									if (shape.core.attachedVersion != body.topologyVersion)
										shape.OnTopologyChanged(view, body.topologyVersion);

									shape.Refresh(view, dt);
								});
						}
					}
				});

			// Update bounds in broad phase.
			for (const Softbody& body : activeSet.bodies)
			{
				for (const ColliderHandle handle : body.attachedColliders)
				{
					const Collider& collider = colliders[handle];

					Math::Bounds bounds = shapes.ComputeBounds(collider.shape, Math::Pose::Identity());
					bounds.min -= speculativeDistance;
					bounds.max += speculativeDistance;

					broadPhase.UpdateProxy(collider.broadPhaseProxy, bounds, broadPhaseMargin);
				}
			}
		}

		// Refreshes the colliders of the softbodies marked dirty.
		void RefreshDirtySoftbodyColliders(SoftbodyCollection& softbodies, ShapeCollection& shapes, BroadPhase& broadPhase, const float broadPhaseMargin, const float speculativeDistance, const float dt)
		{
			// TODO: If the user changes a lot of bodies per step, we should consider multi-threading this.
			for (const SoftbodyHandle handle : softbodies.dirtyColliders)
			{
				// Removed, or a reused handle whose new body isn't dirty: skip
				if (!softbodies.SoftbodyExists(handle))
					continue;

				Softbody& body = softbodies.GetInternalSoftbody(handle);
				if (!body.collidersDirty)
					continue;

				body.collidersDirty = false;
				const SoftbodyView view = body.GetView();

				for (const ColliderHandle colliderHandle : body.attachedColliders)
				{
					const Collider& collider = colliders[colliderHandle];
					shapes.VisitDynamic(collider.shape, [&](auto& shape)
						{
							if (shape.core.attachedVersion != body.topologyVersion)
								shape.OnTopologyChanged(view, body.topologyVersion);

							shape.Refresh(view, dt);
						});

					Math::Bounds bounds = shapes.ComputeBounds(collider.shape, Math::Pose::Identity());
					bounds.min -= speculativeDistance;
					bounds.max += speculativeDistance;

					broadPhase.UpdateProxy(collider.broadPhaseProxy, bounds, broadPhaseMargin);
				}
			}

			softbodies.dirtyColliders.clear();
		}

		// Updates the position and bounds of all colliders belonging to the given rigidbody.
		void UpdateRigidbodyColliders(const RigidbodyHandle body, const RigidbodyCollection& rigidbodies, const ShapeCollection& shapes, BroadPhase& broadPhase, const float broadPhaseMargin, const float speculativeDistance)
		{
			const RigidbodyState& state = rigidbodies.GetInternalState(body);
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
				bounds.min -= speculativeDistance;
				bounds.max += speculativeDistance;

				// Update proxy
				broadPhase.UpdateProxy(collider.broadPhaseProxy, bounds, broadPhaseMargin);
			}
		}

		void RefreshDirtyRigidbodyColliders(RigidbodyCollection& rigidbodies, const ShapeCollection& shapes, BroadPhase& broadPhase, const float broadPhaseMargin, const float speculativeDistance, const float dt)
		{
			std::vector<RigidbodyHandle>& dirty = rigidbodies.dirtyColliders;
			std::sort(dirty.begin(), dirty.end());
			dirty.erase(std::unique(dirty.begin(), dirty.end()), dirty.end());

			for (const RigidbodyHandle body : dirty)
			{
				// Removed, or still asleep, skip
				if (!rigidbodies.RigidbodyExists(body) || rigidbodies.IsRigidbodySleeping(body))
					continue;

				const RigidbodyState& state = rigidbodies.GetInternalState(body);
				const BodySweep sweep = ComputeSweep(rigidbodies.GetInternalVelocity(body), rigidbodies.GetInternalCollisionDetectionMode(body), dt);

				for (const ColliderHandle handle : rigidbodies.GetAttachedColliders(body))
				{
					const Collider& collider = colliders[handle];
					const Math::Pose world = ColliderWorldPose(state, collider);
					worldPose[handle] = world;

					broadPhase.UpdateProxy(collider.broadPhaseProxy, SweptBounds(shapes, collider, world, sweep, speculativeDistance), broadPhaseMargin);
				}
			}

			dirty.clear();
		}

		// Moves a body's colliders' proxies between the broad phase trees: to the static tree when it sleeps, back when it wakes.
		void MoveColliders(const std::vector<ColliderHandle>& colliders, BroadPhase& broadPhase, const bool toStatic)
		{
			for (const ColliderHandle handle : colliders)
			{
				Collider& col = this->colliders[handle];

				BroadPhaseMovedProxy moved;
				col.broadPhaseProxy = toStatic ? broadPhase.MoveToStatic(col.broadPhaseProxy, moved) : broadPhase.MoveToActive(col.broadPhaseProxy, moved);

				if (moved.moved)
					this->colliders[moved.collider].broadPhaseProxy = moved.proxy;
			}
		}

		// Calls f(ColliderHandle) for every collider.
		// Don't modify the collider collection inside the callback.
		template <typename F>
		void ForEach(F&& f) const
		{
			for (int i = 0; i < (int)colliders.size(); i++)
				if (ColliderExists(ColliderHandle(i)))
					f(ColliderHandle(i));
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
