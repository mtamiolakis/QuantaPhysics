#pragma once

#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/NarrowPhase/Collide.h>
#include <Quanta/Collisions/NarrowPhase/PairContext.h>
#include <Quanta/Collisions/NarrowPhase/ContactConstraintWriter.h>

#include <Quanta/Collisions/NarrowPhase/SoftKernels.h>

#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialCollection.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterial.h>

#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>

#include <Quanta/Collisions/Contacts/ContactConstraint.h>
#include <Quanta/Collisions/Contacts/ContactPairCache.h>
#include <Quanta/Collisions/Contacts/ContactConstraintCollection.h>

#include <Quanta/PhysicsWorldOptions.h>

#include <vector>
#include <algorithm>


#include <Quanta/Profiler/Profiler.h>

#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>

namespace Quanta
{
	class NarrowPhase
	{
	private:
		// Dynamic shape colliders that are about to be tested for collision.
		std::vector<ColliderHandle> collidersToPrepare;

		// (c, c) for the self-colliding softbody colliders: the broad phase never pairs a collider with itself.
		std::vector<ColliderPair> selfPairs;

		// How far a collider's body moves in the next step, in speculative mode. 0 for static colliders and discrete bodies.
		static Math::Vector3 GetDisplacement(const RigidbodyCollection& rigidbodies, OwnerHandle owner, float dt)
		{
			if (owner.GetOwnerType() != OwnerType::Rigidbody)
				return Math::Vector3::Zero();

			const RigidbodyMemoryLocation& memLoc = rigidbodies.GetMemoryLocation(owner.GetOwnerHandle());
			const RigidbodySet& set = rigidbodies.bodySets[memLoc.GetSetIndex()];

			if (set.collisionDetectionMode[memLoc.GetIndex()] != CollisionDetectionMode::Speculative)
				return Math::Vector3::Zero();

			return dt * set.vel[memLoc.GetIndex()].linearVel;
		}

		// ----- Generate contacts per type -----

		// Rigid-Rigid
		void GenerateRigidRigidContact(PairContext& ctx, float dt)
		{
			const Math::Vector3 approach = GetDisplacement(ctx.narrowCtx.rigidbodies, ctx.colliderA.owner, dt) - GetDisplacement(ctx.narrowCtx.rigidbodies, ctx.colliderB.owner, dt);
			ctx.margin += approach.Length();

			ContactManifold manifold;
			if (!Collide(ctx.narrowCtx.shapes, ctx.colliderA.shape, ctx.PoseA(), ctx.colliderB.shape, ctx.PoseB(), ctx.margin, manifold))
				return;

			ctx.writer.WriteConvex(ctx, manifold);
		}

		// Soft-Rigid
		void GenerateSoftRigidContact(const PairContext& c)
		{
			const bool softIsA = c.colliderA.owner.GetOwnerType() == OwnerType::Softbody;
			const Collider& soft = softIsA ? c.colliderA : c.colliderB;
			const Collider& rigid = softIsA ? c.colliderB : c.colliderA;
			const Math::Pose& rigidPose = softIsA ? c.PoseB() : c.PoseA();

			c.narrowCtx.shapes.VisitDynamic(soft.shape, [&](const auto& softShape)
				{
					SoftKernels::CollideSoftRigid(c, softShape, soft.owner.GetOwnerHandle(), rigid, rigidPose);
				});
		}

		// Soft-Soft
		void GenerateSoftSoftContact(const PairContext& c)
		{
			const SoftbodyHandle handleA = c.colliderA.owner.GetOwnerHandle();
			const SoftbodyHandle handleB = c.colliderB.owner.GetOwnerHandle();

			const NeighborData* selfNeighbors = c.pair.First() == c.pair.Second() ? &c.narrowCtx.softbodies.GetInternalSoftbody(handleA).neighbors : nullptr;

			c.narrowCtx.shapes.VisitDynamic(c.colliderA.shape, [&](const auto& shapeA)
				{
					c.narrowCtx.shapes.VisitDynamic(c.colliderB.shape, [&](const auto& shapeB)
						{
							SoftKernels::CollideSoftSoft(c, shapeA, handleA, shapeB, handleB, selfNeighbors);
						});
				});
		}

	public:
		// Prepares (repacks positions, rebuilds the acceleration structure of) every dynamic shape the narrow phase will query this substep:
		// those in broad-phase pairs, and those colliding with themselves.
		void PrepareCandidateDynamicShapeColliders(const PhysicsWorldOptions& worldOptions, const BroadPhase& broadPhase, const ColliderCollection& colliders,
			ShapeCollection& shapes, const SoftbodyCollection& softbodies, float margin, Collections::ThreadPool& threadPool)
		{
			collidersToPrepare.clear();
			selfPairs.clear();

			// Colliders in pairs.
			for (const ColliderPair& pair : broadPhase.GetSoftPairs())
			{
				const Collider& colA = colliders.colliders[pair.First()];
				const Collider& colB = colliders.colliders[pair.Second()];

				const bool dynamicA = ShapeCollection::IsDynamic(colA.shape.GetShapeType());
				const bool dynamicB = ShapeCollection::IsDynamic(colB.shape.GetShapeType());
				if (!dynamicA && !dynamicB)
					continue;

				if (dynamicA)
					collidersToPrepare.push_back(pair.First());
				if (dynamicB)
					collidersToPrepare.push_back(pair.Second());
			}

			// Self-colliding colliders.
			for (const Softbody& body : softbodies.GetActiveSet().bodies)
			{
				for (const ColliderHandle handle : body.attachedColliders)
				{
					const Collider& col = colliders.colliders[handle];
					if (col.GetIsTrigger())
						continue;

					bool selfCollision = false;
					shapes.VisitDynamic(col.shape, [&](const auto& shape) { selfCollision = shape.core.selfCollision; });

					if (selfCollision)
					{
						selfPairs.push_back({ handle, handle });
						collidersToPrepare.push_back(handle);
					}
				}
			}

			// A collider can be in several pairs: keep each once.
			std::sort(collidersToPrepare.begin(), collidersToPrepare.end(),
				[](ColliderHandle a, ColliderHandle b) { return (int)a < (int)b; });
			collidersToPrepare.erase(std::unique(collidersToPrepare.begin(), collidersToPrepare.end()), collidersToPrepare.end());

			// One shape per task. Colliders of the same body read the same body, but write only their own shape.
			Utilities::ParallelFor(threadPool, (int)collidersToPrepare.size(), 1, [&](int start, int end, int worker)
				{
					for (int i = start; i < end; i++)
					{
						const Collider& col = colliders.colliders[collidersToPrepare[i]];
						const SoftbodyView view = softbodies.GetInternalSoftbody(col.owner.GetOwnerHandle()).GetView();

						shapes.VisitDynamic(col.shape, [&](auto& shape) { shape.Prepare(view, margin); });
					}
				});
		}

		void GenerateRigidContacts(const BroadPhase& broadPhase, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials,
			const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, const SoftbodyCollection& softbodies,
			ContactPairCache& contactCache, ContactConstraintCollection& contactConstraints, float margin,
			float dt, Quanta::Collections::ThreadPool& threadPool)
		{
			const NarrowPhaseContext ctx{ colliders, shapes, surfaceMaterials, rigidbodies, softbodies };
			ContactConstraintWriter writer(contactCache, contactConstraints, rigidbodies);

			contactCache.PrepareAddChannels(threadPool.GetWorkerCount());
			contactCache.ClearAddStreamsOfType<RigidRigidContactConstraint>();

			const std::vector<ColliderPair>& pairs = broadPhase.GetRigidPairs();
			Utilities::ParallelFor(threadPool, (int)pairs.size(), 4, [&](int start, int end, int worker)
				{
					for (int i = start; i < end; i++)
					{
						PairContext c(ctx, writer, worker, pairs[i], margin);
						GenerateRigidRigidContact(c, dt);
					}
				});
		}

		void GenerateSoftContacts(const BroadPhase& broadPhase, const ColliderCollection& colliders, const SurfaceMaterialCollection& surfaceMaterials,
			const ShapeCollection& shapes, const RigidbodyCollection& rigidbodies, SoftbodyCollection& softbodies, ContactPairCache& contactCache,
			ContactConstraintCollection& contactConstraints, float margin, float dt, Quanta::Collections::ThreadPool& threadPool)
		{
			const NarrowPhaseContext ctx{ colliders, shapes, surfaceMaterials, rigidbodies, softbodies };
			ContactConstraintWriter writer(contactCache, contactConstraints, rigidbodies);

			contactCache.PrepareAddChannels(threadPool.GetWorkerCount());
			
			// Clear old contacts
			contactCache.ClearAddStreamsOfType<RigidParticleContactConstraint>();
			contactCache.ClearAddStreamsOfType<RigidTriangleContactConstraint>();
			contactCache.ClearAddStreamsOfType<ParticleTriangleContactConstraint>();
			contactCache.ClearAddStreamsOfType<ParticleParticleContactConstraint>();

			const std::vector<ColliderPair>& pairs = broadPhase.GetSoftPairs();

			// Parallely detect contacts
			const int pairCount = (int)pairs.size();
			const int totalCount = pairCount + (int)selfPairs.size();

			Utilities::ParallelFor(threadPool, totalCount, 4, [&](int start, int end, int worker)
				{
					for (int i = start; i < end; i++)
					{
						const ColliderPair& pair = i < pairCount ? pairs[i] : selfPairs[i - pairCount];
						const Collider& colA = colliders.colliders[pair.First()];
						const Collider& colB = colliders.colliders[pair.Second()];

						PairContext c(ctx, writer, worker, pairs[i], margin);

						// Soft-Soft contacts (and self collision)
						if (colA.owner.GetOwnerType() == OwnerType::Softbody && colB.owner.GetOwnerType() == OwnerType::Softbody)
						{
							GenerateSoftSoftContact(c);
						}

						// Soft-Rigid contacts
						else
						{
							GenerateSoftRigidContact(c);
						}
					}
				});
		}
	};
}