#pragma once

#include <Quanta/Collisions/NarrowPhase/Collide.h>
#include <Quanta/Collisions/NarrowPhase/PairContext.h>
#include <Quanta/Collisions/NarrowPhase/ContactConstraintWriter.h>
#include <Quanta/Collisions/NarrowPhase/SoftKernels.h>
#include <Quanta/Shapes/ShapeCategory.h>

// One handler per pair of shape categories: it finds the pair's contacts and writes them through the pair's writer.
// Handlers take the pair in either order: categories of A and B may be either way round.
namespace Quanta::PairHandlers
{
	// How far a collider's body moves in the next step, in speculative mode. 0 for static colliders and discrete bodies.
	inline Math::Vector3 GetDisplacement(const RigidbodyCollection& rigidbodies, OwnerHandle owner, float dt)
	{
		if (owner.GetOwnerType() != OwnerType::Rigidbody)
			return Math::Vector3::Zero();

		const RigidbodyMemoryLocation& memLoc = rigidbodies.GetMemoryLocation(owner.GetOwnerHandle());
		const RigidbodySet& set = rigidbodies.bodySets[memLoc.GetSetIndex()];

		if (set.collisionDetectionMode[memLoc.GetIndex()] != CollisionDetectionMode::Speculative)
			return Math::Vector3::Zero();

		return dt * set.vel[memLoc.GetIndex()].linearVel;
	}

	// Convex - Convex 
	inline void ConvexConvex(PairContext& ctx)
	{
		const Math::Vector3 approach = GetDisplacement(ctx.narrowCtx.rigidbodies, ctx.colliderA.owner, ctx.dt) 
			- GetDisplacement(ctx.narrowCtx.rigidbodies, ctx.colliderB.owner, ctx.dt);
		ctx.margin += approach.Length();

		ContactManifold manifold;
		if (!Collide(ctx.narrowCtx.shapes, ctx.colliderA.shape, ctx.PoseA(), ctx.colliderB.shape, ctx.PoseB(), ctx.margin, manifold))
			return;   // Not marked: FlushRigid removes the pair's contact, if it had one

		ctx.writer.WriteConvex(ctx, manifold);
	}

	// Dynamic - Convex
	inline void DynamicConvex(PairContext& ctx)
	{
		const bool softIsA = ctx.colliderA.owner.GetOwnerType() == OwnerType::Softbody;
		const Collider& soft = softIsA ? ctx.colliderA : ctx.colliderB;
		const Collider& rigid = softIsA ? ctx.colliderB : ctx.colliderA;
		const Math::Pose& rigidPose = softIsA ? ctx.PoseB() : ctx.PoseA();

		ctx.narrowCtx.shapes.VisitDynamic(soft.shape, [&](const auto& softShape)
			{
				SoftKernels::CollideSoftRigid(ctx, softShape, soft.owner.GetOwnerHandle(), rigid, rigidPose);
			});
	}

	// Dynamic - Dynamic
	inline void DynamicDynamic(PairContext& ctx)
	{
		const SoftbodyHandle handleA = ctx.colliderA.owner.GetOwnerHandle();
		const SoftbodyHandle handleB = ctx.colliderB.owner.GetOwnerHandle();

		const NeighborData* selfNeighbors = ctx.pair.First() == ctx.pair.Second() ? &ctx.narrowCtx.softbodies.GetInternalSoftbody(handleA).neighbors : nullptr;

		ctx.narrowCtx.shapes.VisitDynamic(ctx.colliderA.shape, [&](const auto& shapeA)
			{
				ctx.narrowCtx.shapes.VisitDynamic(ctx.colliderB.shape, [&](const auto& shapeB)
					{
						SoftKernels::CollideSoftSoft(ctx, shapeA, handleA, shapeB, handleB, selfNeighbors);
					});
			});
	}

	using Handler = void (*)(PairContext& ctx);

	// The handler for each pair of categories, by [category of A][category of B]. nullptr: the pair never makes contacts.
	constexpr Handler kHandlers[(int)ShapeCategory::Count][(int)ShapeCategory::Count] =
	{
		//                 Convex		   NonConvex	  Dynamic
		/* Convex    */ { ConvexConvex,		nullptr,	DynamicConvex	},
		/* NonConvex */ { nullptr,			nullptr,	nullptr			},
		/* Dynamic   */ { DynamicConvex,	nullptr,	DynamicDynamic	},
	};

	// Finds and writes the contacts of one pair, whatever its shapes.
	inline void Dispatch(PairContext& ctx)
	{
		const int categoryA = (int)ShapeCollection::GetCategory(ctx.colliderA.shape.GetShapeType());
		const int categoryB = (int)ShapeCollection::GetCategory(ctx.colliderB.shape.GetShapeType());

		const Handler handler = kHandlers[categoryA][categoryB];
		if (handler != nullptr)
			handler(ctx);
	}
}